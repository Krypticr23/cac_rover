"""Kinematic checks for the arm from urdf/bot.urdf + meshes (numpy only, no ROS).

  * fk(q)          link poses in the base_link frame for joint angles q (rad)
  * torque(q)      static holding torque per arm joint (gravity only), kg*cm
  * check(q)       collision of the moving arm links with the chassis, gate and
                   wheels, between arm links that do not share a joint (e.g. the
                   collector folding back onto arm_3), depth below the ground,
                   arm height above the ground
  * check_path()   the same along the path the driver's slew ramp will take

Obstacles are a 1 cm height map built from points sampled on the chassis /
gate / wheel meshes: a cell is solid between the lowest and highest surface
point in it (walls are solid, the open hopper interior is free above its floor,
so the arm may reach into the hopper).
Masses are the URDF's (CAD) values, so torques are only as good as those.
"""
import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np

G = 9.81
KGCM = 0.0980665          # N*m per kg*cm
ARM_ROOT_JOINT = 'arm_yaw'
OBSTACLE_LINKS = ['base_link', 'Gate_1', 'Wheels__1__1', 'Wheels_1', 'Wheels__2__1', 'Wheels__3__1']


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_rot(a, th):
    a = np.asarray(a, float) / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(th) * k + (1 - math.cos(th)) * k @ k


def _origin(el):
    T = np.eye(4)
    if el is not None:
        T[:3, 3] = [float(v) for v in el.get('xyz', '0 0 0').split()]
        T[:3, :3] = _rpy(*[float(v) for v in el.get('rpy', '0 0 0').split()])
    return T


def _stl_triangles(path):
    b = open(path, 'rb').read()
    if b[:5] == b'solid' and b'facet' in b[:512]:
        v = [list(map(float, l.split()[1:4])) for l in b.decode(errors='ignore').splitlines()
             if l.strip().startswith('vertex')]
        return np.array(v).reshape(-1, 3, 3)
    n = struct.unpack('<I', b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(float)


def _sample_surface(tris, spacing):
    """Points on the triangles, about one per spacing^2 of area, plus the vertices."""
    rng = np.random.default_rng(0)
    e1, e2 = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    area = 0.5 * np.linalg.norm(np.cross(e1, e2), axis=1)
    n = np.ceil(area / spacing ** 2).astype(int)
    idx = np.repeat(np.arange(len(tris)), n)
    u, v = rng.random(len(idx)), rng.random(len(idx))
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    pts = tris[idx, 0] + u[:, None] * e1[idx] + v[:, None] * e2[idx]
    return np.vstack([pts, tris.reshape(-1, 3)])


class ArmModel:
    def __init__(self, urdf_path, mesh_dir, arm_spacing=0.012, obstacle_spacing=0.006,
                 cell=0.01, margin=0.015):
        root = ET.parse(urdf_path).getroot()
        self.links, self.joints = {}, {}
        for l in root.findall('link'):
            inert = l.find('inertial')
            mass = float(inert.find('mass').get('value')) if inert is not None else 0.0
            com = _origin(inert.find('origin') if inert is not None else None)[:3, 3]
            vis = l.find('visual')
            mesh = None
            if vis is not None and vis.find('geometry/mesh') is not None:
                m = vis.find('geometry/mesh')
                scale = float(m.get('scale', '1 1 1').split()[0])
                mesh = (os.path.join(mesh_dir, os.path.basename(m.get('filename'))), scale,
                        _origin(vis.find('origin')))
            self.links[l.get('name')] = {'mass': mass, 'com': com, 'mesh': mesh}
        for j in root.findall('joint'):
            ax = j.find('axis')
            self.joints[j.get('name')] = {
                'type': j.get('type'), 'parent': j.find('parent').get('link'),
                'child': j.find('child').get('link'), 'T': _origin(j.find('origin')),
                'axis': np.array([float(v) for v in ax.get('xyz').split()]) if ax is not None else None}
        self.children = {}
        for n, j in self.joints.items():
            self.children.setdefault(j['parent'], []).append(n)
        self.base = 'base_link'
        # moving arm links = everything below arm_yaw
        self.arm_links = self._subtree_links(self.joints[ARM_ROOT_JOINT]['child'])
        self.arm_joints = [n for n, j in self.joints.items()
                           if j['type'] == 'revolute' and j['child'] in self.arm_links]
        self.margin = margin
        self.cell = cell
        T0 = self.fk({})
        # ground = lowest wheel point at zero
        obs = []
        for ln in OBSTACLE_LINKS:
            if ln in self.links and self.links[ln]['mesh']:
                obs.append(self._transform(T0[ln], self._link_points(ln, obstacle_spacing)))
        obs = np.vstack(obs)
        self.ground_z = float(min(p[:, 2].min() for p in
                                  [self._transform(T0[w], self._link_points(w, 0.02))
                                   for w in OBSTACLE_LINKS if w.startswith('Wheels')]))
        ij = np.floor(obs[:, :2] / cell).astype(int)
        self.ij0 = ij.min(0)
        ij -= self.ij0
        shape = ij.max(0) + 1
        self.zmin = np.full(shape, np.inf)
        self.zmax = np.full(shape, -np.inf)
        np.minimum.at(self.zmin, (ij[:, 0], ij[:, 1]), obs[:, 2])
        np.maximum.at(self.zmax, (ij[:, 0], ij[:, 1]), obs[:, 2])
        self.arm_pts = {ln: self._link_points(ln, arm_spacing) for ln in self.arm_links
                        if self.links[ln]['mesh']}
        # self-collision: pairs of arm links not joined by a joint, coarser points
        joined = {frozenset((j['parent'], j['child'])) for j in self.joints.values()}
        names = list(self.arm_pts)
        self.self_pairs = [(a, b) for i, a in enumerate(names) for b in names[i + 1:]
                           if frozenset((a, b)) not in joined]
        rng = np.random.default_rng(1)
        self.self_pts = {ln: p[rng.permutation(len(p))[:500]] for ln, p in self.arm_pts.items()}

    # ------------------------------------------------------------ basics
    def _subtree_links(self, link):
        out = [link]
        for jn in self.children.get(link, []):
            out += self._subtree_links(self.joints[jn]['child'])
        return out

    def _link_points(self, ln, spacing):
        path, scale, Tvis = self.links[ln]['mesh']
        pts = _sample_surface(_stl_triangles(path) * scale, spacing)
        return self._transform(Tvis, pts)

    @staticmethod
    def _transform(T, pts):
        return pts @ T[:3, :3].T + T[:3, 3]

    def fk(self, q):
        """q: joint -> rad (missing = 0). Returns link -> 4x4 in base_link."""
        out = {self.base: np.eye(4)}
        stack = [self.base]
        while stack:
            p = stack.pop()
            for jn in self.children.get(p, []):
                j = self.joints[jn]
                T = out[p] @ j['T']
                if j['type'] in ('revolute', 'continuous') and q.get(jn):
                    R = np.eye(4)
                    R[:3, :3] = _axis_rot(j['axis'], q[jn])
                    T = T @ R
                elif j['type'] == 'prismatic' and q.get(jn):
                    D = np.eye(4)
                    D[:3, 3] = j['axis'] * q[jn]
                    T = T @ D
                out[j['child']] = T
                stack.append(j['child'])
        return out

    # ------------------------------------------------------------ checks
    def torque(self, q, Ts=None):
        """Gravity holding torque per arm joint, kg*cm (absolute value)."""
        Ts = Ts or self.fk(q)
        gvec = np.array([0, 0, -G])
        out = {}
        for jn in self.arm_joints:
            j = self.joints[jn]
            Tj = Ts[j['child']]
            axis = Tj[:3, :3] @ (j['axis'] / np.linalg.norm(j['axis']))
            pj = Tj[:3, 3]
            tau = 0.0
            for ln in self._subtree_links(j['child']):
                L = self.links[ln]
                c = self._transform(Ts[ln], L['com'][None])[0]
                tau += axis @ np.cross(c - pj, L['mass'] * gvec)
            out[jn] = abs(tau) / KGCM
        return out

    def check(self, q, dig_depth=0.05):
        """q in rad. Returns dict: hits (arm links touching the chassis/wheels/gate, or
        'a~b' for two arm links touching each other), below_ground (link list),
        height (m above ground, highest arm point), torque (kg*cm), reach_xy (m)."""
        Ts = self.fk(q)
        hits, low, zmax, reach = [], [], -np.inf, 0.0
        for ln, pts in self.arm_pts.items():
            p = self._transform(Ts[ln], pts)
            zmax = max(zmax, p[:, 2].max())
            reach = max(reach, float(np.abs(p[:, :2]).max()))
            if (p[:, 2] < self.ground_z - dig_depth).any():
                low.append(ln)
            ij = np.floor(p[:, :2] / self.cell).astype(int) - self.ij0
            ok = (ij >= 0).all(1) & (ij < self.zmin.shape).all(1)
            ij, z = ij[ok], p[ok, 2]
            lo, hi = self.zmin[ij[:, 0], ij[:, 1]], self.zmax[ij[:, 0], ij[:, 1]]
            if ((z > lo - self.margin) & (z < hi + self.margin)).any():
                hits.append(ln)
        for a, b in self.self_pairs:
            pa = self._transform(Ts[a], self.self_pts[a])
            pb = self._transform(Ts[b], self.self_pts[b])
            d2 = ((pa[:, None, :] - pb[None, :, :]) ** 2).sum(-1)
            if d2.min() < self.margin ** 2:
                hits.append(f'{a}~{b}')
        return {'hits': hits, 'below_ground': low, 'height': float(zmax - self.ground_z),
                'torque': self.torque(q, Ts), 'reach': reach}

    def ramp_path(self, q_from, q_to, step):
        """Joint-space waypoints the driver's ramp passes through (every joint moves
        at the same speed and stops when it arrives), every `step` rad."""
        cur = dict(q_from)
        path = [dict(cur)]
        while any(abs(q_to[k] - cur[k]) > 1e-9 for k in q_to):
            for k in q_to:
                d = q_to[k] - cur[k]
                cur[k] += max(-step, min(step, d))
            path.append(dict(cur))
        return path

    def check_path(self, q_from, q_to, dig_depth=0.05, step=math.radians(4)):
        """First bad waypoint along the ramp as (q, check) or None."""
        for q in self.ramp_path(q_from, q_to, step):
            c = self.check(q, dig_depth)
            if c['hits'] or c['below_ground']:
                return q, c
        return None
