#!/usr/bin/env python3
"""
Last check between Nav2 and the wheels: no driving INTO something the depth camera has seen.

    velocity_smoother -> /cmd_vel_nav_raw -> obstacle_stop.py -> /cmd_vel -> rover_bridge.py

(nav.launch.py obstacle_stop:=true, the default on the real rover.) Only Nav2's driving
goes through it. The mission's own moves (digging, the berm) publish /cmd_vel directly and
are NOT checked: they touch sand on purpose. /estop and RC work as before.

Why: 2026-12-23, first run without tags. The costmap's obstacle cloud dropped everything
within 0.9 m ahead (a self-filter box sized for the big rover) and the outline was 8 cm
narrow on the left: the rover drove into a chair it had mapped. This node shares neither
the costmap nor the planner, so one wrong setting there cannot do that again.

HOW  The ground in view is fitted as a plane first (a tilted mount, the chassis pitching).
Points more than min_height above the ground next to them, and cells more than hole_depth
below the plane with a sharp edge (craters, filled back to the rim the camera cannot see
behind), are kept as 5 cm cells in the odom frame. Slopes are neither. The same cells go
out on /obstacle_stop/grid for Nav2's costmaps (stop_layer), so it plans around them. The camera sees nothing close to the wheels, so a cell stays after it leaves
the view, for `keep` s, and goes early only when the camera looks through its place
repeatedly from >= 0.5 m. Each command is rolled forward `horizon` s; if the outline would
come within `margin` of a cell, and closer than it is now, the command becomes zero.
Moving away is always allowed. No depth or odometry for `stale` s: zero.

NOT covered: anything lower than min_height, and anything the camera never saw (behind,
beside). Holes are tested on synthetic terrain only, not on real sand (2026-12-23).
Status: /obstacle_stop/status (std_msgs/String).
"""
import array
import math

import numpy as np


class ObstacleMemory:
    """Numpy only, no ROS, so recordings can be replayed through it."""

    def __init__(self, k, cam_t, cam_r, body, margin=0.07, horizon=1.5, min_height=0.05, hole_depth=0.07,
                 max_height=1.0, max_range=2.2, keep=60.0, vox=0.05, min_pts=3, min_frames=3):
        self.fx, self.fy, self.cx, self.cy = k[0], k[4], k[2], k[5]
        self.t, self.R = np.asarray(cam_t, float), np.asarray(cam_r, float)      # optical -> base_footprint
        self.front, self.rear, self.left, self.right = body
        self.margin, self.horizon, self.keep, self.vox = margin, horizon, keep, vox
        self.min_height, self.hole_depth = min_height, hole_depth
        self.max_height, self.max_range = max_height, max_range
        self.min_pts, self.min_frames = min_pts, min_frames
        self.cells = {}     # (i, j) -> [last seen, frames seen, frames it looked gone, z above base (None: hole)]
        self.plane = np.zeros(3)             # ground: z = a x + b y + c in base_footprint
        self.plane_ok = False

    def fit_ground(self, q):
        """The ground in view as a plane: takes out a tilted camera mount and the chassis pitching."""
        n = q[(q[:, 0] > 0.6) & (q[:, 0] < 2.2) & (np.abs(q[:, 2]) < 0.30)]
        if len(n) < 300:
            return
        A = np.c_[n[:, :2], np.ones(len(n))]
        best, score = None, 0
        rng = np.random.default_rng(0)       # RANSAC: a chair or a box in view must not tip the plane
        sub = rng.choice(len(n), min(len(n), 1500), replace=False)
        for tri in rng.choice(len(n), (60, 3)):
            try:
                pl = np.linalg.solve(A[tri], n[tri, 2])
            except np.linalg.LinAlgError:
                continue
            if abs(pl[0]) > 0.20 or abs(pl[1]) > 0.20 or abs(pl[2]) > 0.20:
                continue
            m = int((np.abs(n[sub, 2] - A[sub] @ pl) < 0.02).sum())
            if m > score:
                best, score = pl, m
        if best is None or score < 0.35 * len(sub):
            return
        for tol in (0.03, 0.02):
            m = np.abs(n[:, 2] - A @ best) < tol
            best = np.linalg.lstsq(A[m], n[m, 2], rcond=None)[0]
        self.plane = best if not self.plane_ok else 0.6 * self.plane + 0.4 * best
        self.plane_ok = True

    def tilt(self):
        """(pitch, roll) deg the camera TF is off by, as the ground shows it."""
        return tuple(math.degrees(math.atan(v)) for v in self.plane[:2])

    def look(self, z, step=4):
        """One depth image -> obstacle cells {(i, j): z}, hole cells, level cells, in base_footprint."""
        v, u = np.mgrid[0:z.shape[0]:step, 0:z.shape[1]:step]
        d = z[::step, ::step]
        ok = np.isfinite(d) & (d > 0.15) & (d < self.max_range + 0.6)
        d, u, v = d[ok], u[ok], v[ok]
        q = np.stack([(u - self.cx) / self.fx * d, (v - self.cy) / self.fy * d, d], -1) @ self.R.T + self.t
        inside = ((q[:, 0] < self.front) & (q[:, 0] > self.rear) & (q[:, 1] < self.left) & (q[:, 1] > self.right))
        q = q[~inside]                       # the rover itself: its real outline, nothing more
        self.fit_ground(q)
        q = q[q[:, 0] < self.max_range]
        if not len(q):
            return {}, set(), set()
        h = q[:, 2] - (q[:, :2] @ self.plane[:2] + self.plane[2])
        ij = np.floor(q[:, :2] / self.vox).astype(int)
        pad = 7
        o = ij.min(0) - pad
        ij -= o
        shape = tuple(ij.max(0) + pad + 1)
        flat = np.ravel_multi_index(ij.T, shape)
        cnt = np.bincount(flat, minlength=shape[0] * shape[1]).reshape(shape)
        mean = np.bincount(flat, h, minlength=cnt.size).reshape(shape) / np.maximum(cnt, 1)
        seen = cnt >= self.min_pts

        def spread(a, r, f):                 # min / max over a disc of r cells
            g = a.copy()
            for i in range(-r, r + 1):
                for j in range(-r, r + 1):
                    if i * i + j * j <= r * r:
                        g = f(g, np.roll(a, (i, j), (0, 1)))
            return g
        far = np.clip((np.arange(shape[0]) + o[0]) * self.vox - 1.0, 0, None)[:, None]   # depth noise grows
        low = np.maximum(spread(np.where(seen, mean, np.inf), 4, np.minimum), -0.03)
        low = np.where(np.isfinite(low), low, 0.0)
        up = h - low[ij[:, 0], ij[:, 1]]
        hit = ((up > self.min_height + 0.02 * far[ij[:, 0], 0]) | (h > 0.35)) & (h < self.max_height)
        nh = np.bincount(flat[hit], minlength=cnt.size).reshape(shape)
        zs = np.bincount(flat[hit], q[hit, 2], minlength=cnt.size).reshape(shape) / np.maximum(nh, 1)
        obst = {(a + o[0], b + o[1]): float(zs[a, b]) for a, b in zip(*np.where(nh >= self.min_pts))}
        # holes: clearly under the plane AND a sharp drop from what is around (a gentle slope is neither)
        high = np.minimum(spread(np.where(seen, mean, -np.inf), 6, np.maximum), 0.03)
        hole = seen & (mean < -(self.hole_depth + 0.02 * far)) & (high - mean > self.hole_depth + 0.03 + 0.02 * far)
        level = seen & (np.abs(mean) < 0.04) & (nh == 0)
        holes = set()
        for a, b in zip(*np.where(hole)):
            # the camera sees a bowl's far wall only: fill back towards it to the last level ground
            x, y = (a + o[0] + 0.5) * self.vox, (b + o[1] + 0.5) * self.vox
            dx, dy = self.t[0] - x, self.t[1] - y
            n = math.hypot(dx, dy)
            for r in np.arange(0, min(0.55, n), self.vox / 2):
                c = (int(math.floor((x + dx / n * r) / self.vox)), int(math.floor((y + dy / n * r) / self.vox)))
                g = (c[0] - o[0], c[1] - o[1])
                if 0 <= g[0] < shape[0] and 0 <= g[1] < shape[1] and level[g]:
                    break
                holes.add(c)
        return obst, holes, {(a + o[0], b + o[1]) for a, b in zip(*np.where(level))}

    def see(self, z, pose, now):
        x, y, a = pose
        c, s = math.cos(a), math.sin(a)

        def world(cells):
            out = {}
            for i, j in cells:
                f, l = (i + 0.5) * self.vox, (j + 0.5) * self.vox
                out[(math.floor((x + c * f - s * l) / self.vox), math.floor((y + s * f + c * l) / self.vox))] = (i, j)
            return out
        obst, holes, level = self.look(z)
        new = {k: obst[b] for k, b in world(obst).items()}
        new.update({k: None for k in world(holes) if k not in new})
        flatc = world(level)
        for kk, zz in new.items():
            o = self.cells.get(kk)
            self.cells[kk] = [now, (o[1] if o else 0) + 1, 0, zz]
        if not self.cells:
            return
        keys = list(self.cells)
        P = (np.array(keys, float) + 0.5) * self.vox - (x, y)
        zc = [0.0 if self.cells[k][3] is None else self.cells[k][3] for k in keys]
        base = np.c_[c * P[:, 0] + s * P[:, 1], -s * P[:, 0] + c * P[:, 1], zc]
        opt = (base - self.t) @ self.R       # back to the optical frame
        for kk, (ox, oy, oz) in zip(keys, opt):
            cell = self.cells[kk]
            if now - cell[0] > self.keep:
                del self.cells[kk]
                continue
            if cell[0] == now:
                continue
            gone = None
            if cell[3] is None or cell[3] < 0.15:        # a hole or something low: gone when it looks level
                gone = True if kk in flatc else None
            elif 0.5 < oz < self.max_range:              # something tall: gone when the camera sees through it
                u, v = int(self.fx * ox / oz + self.cx), int(self.fy * oy / oz + self.cy)
                if 4 <= u < z.shape[1] - 4 and 4 <= v < z.shape[0] - 4:
                    patch = z[v - 4:v + 5, u - 4:u + 5]
                    gone = bool(np.isfinite(patch).all() and patch.min() > oz + 0.30)
            if gone:
                cell[2] += 1
                if cell[2] >= 8 or cell[1] < self.min_frames:
                    del self.cells[kk]
            elif gone is False:
                cell[2] = 0

    def solid(self):
        return [k for k, o in self.cells.items() if o[1] >= self.min_frames]

    def _clearance(self, P, pose):
        """Distance from the outline at pose to the nearest cell; negative inside."""
        d = P - pose[:2]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        f, l = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
        dx = np.maximum(self.rear - f, f - self.front)
        dy = np.maximum(self.right - l, l - self.left)
        out = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0))
        gap = np.where((dx < 0) & (dy < 0), np.maximum(dx, dy), out)
        i = int(gap.argmin())
        return float(gap[i]), (float(f[i]), float(l[i]))

    def check(self, v, w, pose):
        """(blocked, closest gap in m, where it is now (ahead, left)) for a command."""
        P = np.array(self.solid(), float)
        if not len(P) or (abs(v) < 1e-3 and abs(w) < 1e-3):
            return False, math.inf, None
        P = (P + 0.5) * self.vox
        P = P[np.hypot(P[:, 0] - pose[0], P[:, 1] - pose[1]) < 1.5]
        if not len(P):
            return False, math.inf, None
        now, _ = self._clearance(P, pose)
        x, y, a = pose
        worst, where, dt = math.inf, None, 0.1
        for _ in range(max(1, round(self.horizon / dt))):
            a += w * dt
            x += v * math.cos(a) * dt
            y += v * math.sin(a) * dt
            g, p = self._clearance(P, (x, y, a))
            if g < worst:
                worst, where = g, p
        return worst < self.margin and worst < now - 0.005, worst, where


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    class ObstacleStop(Node):
        def __init__(self):
            super().__init__('obstacle_stop')
            p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
            self.body = [float(v) for v in p('body', '0.28,-0.28,0.385,-0.385').split(',')]
            if len(self.body) != 4 or not (self.body[0] > 0 > self.body[1] and self.body[2] > 0 > self.body[3]):
                raise RuntimeError(f"body must be 'front,rear,left,right' (rear, right negative): {self.body}")
            self.kw = {k: float(p(k, d)) for k, d in (('margin', 0.07), ('horizon', 1.5), ('min_height', 0.05),
                                                       ('hole_depth', 0.07), ('max_range', 2.2), ('keep', 60.0))}
            self.stale, self.hold = float(p('stale', 1.0)), float(p('hold', 1.0))
            self.mem = self.k = self.pose = None
            self.t_depth = self.t_odom = self.t_used = -1e9
            self.t_block, self.state, self.missing = -1e9, '', 'no depth'
            self.tf = Buffer()
            self.tfl = TransformListener(self.tf, self)
            self.out = self.create_publisher(Twist, p('cmd_out', '/cmd_vel'), 10)
            self.stat = self.create_publisher(String, '/obstacle_stop/status', 10)
            self.create_subscription(Twist, p('cmd_in', '/cmd_vel_nav_raw'), self.on_cmd, 10)
            self.create_subscription(Odometry, p('odom_topic', '/odometry/filtered'), self.on_odom, 20)
            self.create_subscription(CameraInfo, p('info_topic', '/camera/camera/aligned_depth_to_color/camera_info'),
                                     self.on_info, qos_profile_sensor_data)
            self.create_subscription(Image, p('depth_topic', '/camera/camera/aligned_depth_to_color/image_raw'),
                                     self.on_depth, qos_profile_sensor_data)
            self.create_timer(1.0, lambda: self.stat.publish(String(data=self.describe())))
            # the same cells for Nav2 (nav.launch.py's stop_layer), so it plans around them
            self.grid = self.create_publisher(OccupancyGrid, '/obstacle_stop/grid', QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            self.create_timer(0.5, self.send_grid)
            self.warned = False

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_info(self, m):
            self.k = m.k

        def on_odom(self, m):
            q, r = m.pose.pose.orientation, m.pose.pose.position
            self.pose = (r.x, r.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            self.t_odom = self.now()

        def on_depth(self, m):
            t = self.now()
            if t - self.t_used < 0.18:                                            # ~5 Hz
                return
            if self.k is None or self.pose is None:
                self.missing = 'no camera_info' if self.k is None else 'no odometry'
                return
            if self.mem is None:
                try:
                    f = self.tf.lookup_transform('base_footprint', m.header.frame_id, Time()).transform
                except Exception as e:   # TF not up yet: stays blocked
                    self.missing = f'no camera TF ({e})'
                    return
                q = f.rotation
                x, y, z, w = q.x, q.y, q.z, q.w
                R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
                self.mem = ObstacleMemory(self.k, (f.translation.x, f.translation.y, f.translation.z), R,
                                          self.body, **self.kw)
            if m.encoding in ('16UC1', 'mono16'):
                d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width] * 0.001
            elif m.encoding == '32FC1':
                d = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width].astype(float)
            else:
                self.get_logger().error(f'depth encoding {m.encoding} not supported', once=True)
                return
            self.t_used = t
            self.mem.see(np.where(d > 0, d, np.nan), self.pose, t)
            self.t_depth, self.missing = t, 'no depth'

        def send_grid(self):
            half, vox = 60, self.mem.vox if self.mem else 0.05       # 6 x 6 m round the rover, always
            x, y = self.pose[:2] if self.pose else (0.0, 0.0)        # sent: a static layer waits for it
            i0, j0 = math.floor(x / vox) - half, math.floor(y / vox) - half
            g = np.zeros((2 * half, 2 * half), np.int8)
            for i, j in (self.mem.solid() if self.mem else ()):
                if 0 <= i - i0 < 2 * half and 0 <= j - j0 < 2 * half:
                    g[j - j0, i - i0] = 100
            m = OccupancyGrid()
            m.header.frame_id, m.header.stamp = 'odom', self.get_clock().now().to_msg()
            m.info.resolution, m.info.width, m.info.height = vox, 2 * half, 2 * half
            m.info.origin.position.x, m.info.origin.position.y = i0 * vox, j0 * vox
            m.info.origin.orientation.w = 1.0
            m.data = array.array('b', g.tobytes())
            self.grid.publish(m)
            if self.mem and self.mem.plane_ok and not self.warned:
                p, r = self.mem.tilt()
                if max(abs(p), abs(r)) > 3.0:
                    self.warned = True
                    self.get_logger().warn(f'camera mount off by about {p:+.1f} deg pitch, {r:+.1f} deg roll against '
                                           'the ground: re-measure camera_pitch_deg / camera_roll_deg')

        def why_blind(self):
            t = self.now()
            if t - self.t_depth > self.stale:
                return self.missing
            if t - self.t_odom > self.stale:
                return 'no odometry'
            return ''

        def describe(self):
            n = len(self.mem.cells) if self.mem else 0
            return f'{self.why_blind() or self.state or "clear"}, {n} obstacle cells'

        def on_cmd(self, m):
            blind, state = self.why_blind(), ''
            if abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3:
                if blind:
                    state = f'STOPPED: {blind}'
                else:
                    hit, gap, at = self.mem.check(m.linear.x, m.angular.z, self.pose)
                    if hit:
                        self.t_block = self.now()
                        state = f'STOPPED: obstacle {at[0]:+.2f} m ahead, {at[1]:+.2f} m left of centre'
                    elif self.now() - self.t_block < self.hold:
                        state = self.state or 'STOPPED: obstacle'
            if state and not self.state:
                self.get_logger().warn(state)
            elif self.state and not state:
                self.get_logger().info('clear, Nav2 is driving again')
            self.state = state
            self.out.publish(Twist() if state else m)

    rclpy.init()
    n = ObstacleStop()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            n.out.publish(Twist())
            rclpy.shutdown()


if __name__ == '__main__':
    main()
