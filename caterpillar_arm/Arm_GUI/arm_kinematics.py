"""Arm drawing geometry (side view of shoulder/elbow/scoop, top view of the yaw dial). Pure Python.

Servo angle -> link angle, per joint:  link = sign * (servo - offset)  (degrees).
The shoulder link is measured above the horizontal, each later link from the one before it.
The sign/offset numbers in arm_config.json are a starting guess: tune them until the drawing matches the real arm.
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG = os.path.join(HERE, 'arm_config.json')


def load_config(path=None):
    with open(path or DEFAULT_CONFIG, encoding='utf-8') as f:
        cfg = json.load(f)
    for key in ('min_deg', 'max_deg', 'home_deg'):
        if len(cfg[key]) != 4:
            raise ValueError('%s needs 4 values' % key)
    if len(cfg['link_lengths_cm']) != 3 or len(cfg['sign']) != 3 or len(cfg['offset']) != 3:
        raise ValueError('link_lengths_cm, sign and offset need 3 values')
    return cfg


def clamp_pose(cfg, angles):
    return [max(cfg['min_deg'][i], min(cfg['max_deg'][i], float(a))) for i, a in enumerate(angles)]


def link_angles(cfg, angles):
    """Absolute direction (deg above horizontal) of the shoulder, elbow and scoop links."""
    a1 = cfg['sign'][0] * (angles[1] - cfg['offset'][0])
    a2 = a1 + cfg['sign'][1] * (angles[2] - cfg['offset'][1])
    a3 = a2 + cfg['sign'][2] * (angles[3] - cfg['offset'][2])
    return a1, a2, a3


def joint_points(cfg, angles):
    """[(x, y)] in cm for the base, shoulder end, elbow end and scoop tip. x forward, y up."""
    pts = [(0.0, 0.0)]
    for length, ang in zip(cfg['link_lengths_cm'], link_angles(cfg, angles)):
        x, y = pts[-1]
        pts.append((x + length * math.cos(math.radians(ang)), y + length * math.sin(math.radians(ang))))
    return pts


def angle_for_drag(cfg, angles, joint, target_xy):
    """Servo angle (1 shoulder, 2 elbow, 3 scoop) that points that link at `target_xy` (cm), others unchanged."""
    pts = joint_points(cfg, angles)
    ox, oy = pts[joint - 1]
    absolute = math.degrees(math.atan2(target_xy[1] - oy, target_xy[0] - ox))
    parent = 0.0 if joint == 1 else link_angles(cfg, angles)[joint - 2]
    relative = (absolute - parent + 180.0) % 360.0 - 180.0
    k = joint - 1
    servo = cfg['offset'][k] + relative / cfg['sign'][k]
    return max(cfg['min_deg'][joint], min(cfg['max_deg'][joint], servo))


def yaw_dial_angle(cfg, yaw_servo):
    """Dial pointer angle in degrees clockwise from straight ahead."""
    return cfg['yaw_sign'] * (yaw_servo - cfg['yaw_center_deg'])


def yaw_from_dial(cfg, dial_deg):
    servo = cfg['yaw_center_deg'] + dial_deg / cfg['yaw_sign']
    return max(cfg['min_deg'][0], min(cfg['max_deg'][0], servo))


# ---------------------------------------------------------------- touch mode: position the wrist, aim the scoop

def _servo_for(cfg, k, relative_deg, near):
    """Servo angle of link k (0 shoulder, 1 elbow, 2 scoop) for a link angle `relative_deg` (from its parent),
    picking the 360-degree copy inside the servo's limits (else nearest to them) and then nearest to `near`."""
    lo, hi = cfg['min_deg'][k + 1], cfg['max_deg'][k + 1]
    cands = [cfg['offset'][k] + (relative_deg + 360.0 * n) / cfg['sign'][k] for n in (-1, 0, 1)]
    inside = [c for c in cands if lo - 1e-9 <= c <= hi + 1e-9]
    pool = inside or cands
    best = min(pool, key=lambda c: abs(c - near))
    return max(lo, min(hi, best))


def solve_wrist(cfg, angles, wrist_xy, scoop_abs_deg=None):
    """Inverse kinematics for the two big links: servo angles [yaw, shoulder, elbow, scoop] that put the END of the
    elbow link (the joint between the elbow link and the scoop link) at `wrist_xy` (cm, x forward, y up), keeping
    the scoop link's absolute direction `scoop_abs_deg` (default: unchanged). A target out of reach is pulled onto
    the nearest reachable point; both elbow bends are tried and the one that lands closest (then nearest to the
    present pose) wins. Yaw is not touched."""
    l1, l2 = cfg['link_lengths_cm'][0], cfg['link_lengths_cm'][1]
    if scoop_abs_deg is None:
        scoop_abs_deg = link_angles(cfg, angles)[2]
    x, y = wrist_xy
    d = math.hypot(x, y)
    lo_r, hi_r = abs(l1 - l2) + 1e-6, l1 + l2 - 1e-6
    if d < 1e-9:
        x, y, d = lo_r, 0.0, lo_r
    if d > hi_r or d < lo_r:
        s = (hi_r if d > hi_r else lo_r) / d
        x, y, d = x * s, y * s, d * s
    cos_beta = max(-1.0, min(1.0, (d * d - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))
    best = None
    for sign in (1.0, -1.0):
        beta = sign * math.acos(cos_beta)
        a1 = math.degrees(math.atan2(y, x) - math.atan2(l2 * math.sin(beta), l1 + l2 * math.cos(beta)))
        a2 = a1 + math.degrees(beta)
        s1 = _servo_for(cfg, 0, a1, angles[1])
        s2 = _servo_for(cfg, 1, a2 - a1, angles[2])
        trial = [angles[0], s1, s2, angles[3]]
        a1c, a2c, _ = link_angles(cfg, trial)
        s3 = _servo_for(cfg, 2, scoop_abs_deg - a2c, angles[3])
        trial[3] = s3
        wx, wy = joint_points(cfg, trial)[2]
        err = math.hypot(wx - x, wy - y)
        score = (round(err, 3), abs(s1 - angles[1]) + abs(s2 - angles[2]))
        if best is None or score < best[0]:
            best = (score, trial)
    return best[1]


def aim_scoop(cfg, angles, target_xy):
    """Servo angles with the scoop link pointing from the wrist toward `target_xy` (cm); the rest unchanged."""
    out = list(angles)
    out[3] = angle_for_drag(cfg, angles, 3, target_xy)
    return out


def apply_touch(cfg, angles, position_xy=None, angle_xy=None):
    """One touch frame. position_xy: the finger that places the wrist (inverse kinematics). angle_xy: the finger that
    turns the scoop (the scoop link points from the wrist toward it). Either may be None."""
    pose = list(angles)
    if position_xy is not None:
        pose = solve_wrist(cfg, pose, position_xy)                 # the scoop keeps its direction in the world
    if angle_xy is not None:
        pose = aim_scoop(cfg, pose, angle_xy)
    return pose


# ---------------------------------------------------------------- scoop fix mode: move the wrist, scoop angle held

def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def level_step(cfg, pose, goal_xy, scoop_deg, max_joint_deg, step_cm=2.0):
    """One small move of scoop fix mode: the wrist (end of the elbow link) toward `goal_xy`, the scoop link toward
    `scoop_deg` above the horizontal. No servo moves more than `max_joint_deg`, so a real arm can follow without the
    scoop tipping. Returns the new pose, or None if no further move is possible (arrived, or a servo limit: the scoop
    angle is never given up to get closer)."""
    wx, wy = joint_points(cfg, pose)[2]
    now = link_angles(cfg, pose)[2]
    turn = wrap_deg(scoop_deg - now)
    dx, dy = goal_xy[0] - wx, goal_xy[1] - wy
    dist = math.hypot(dx, dy)
    if dist < 0.05 and abs(turn) < 0.1:
        return None
    turn_step = max(-max_joint_deg, min(max_joint_deg, turn))
    # Near full stretch the elbow can bend either way: take the side the goal needs (the elbow has far more
    # travel one way than the other). Away from full stretch it keeps its present side.
    ref = list(pose)
    straight = cfg['offset'][1]
    if abs(pose[2] - straight) < 10.0:
        probe = [pose[0], pose[1], straight - 30.0, pose[3]]
        side = -1.0 if solve_wrist(cfg, probe, goal_xy, scoop_deg)[2] <= straight else 1.0
        ref[2] = straight + 12.0 * side
    for n in range(11):                       # shorter and shorter moves (near full stretch the elbow turns fast)
        f = 0.5 ** n
        move = min(1.0, step_cm / dist) * f if dist > 1e-9 else 0.0
        aim = scoop_deg if abs(turn) <= 0.25 else now + turn_step * f
        trial = solve_wrist(cfg, ref, (wx + dx * move, wy + dy * move), aim)
        if max(abs(trial[i] - pose[i]) for i in (1, 2, 3)) > max_joint_deg + 1e-6:
            continue
        if abs(wrap_deg(link_angles(cfg, trial)[2] - aim)) > 0.25:
            continue                          # the scoop servo cannot hold the angle there
        tx, ty = joint_points(cfg, trial)[2]
        left = math.hypot(goal_xy[0] - tx, goal_xy[1] - ty)
        if abs(turn) >= 0.1:                  # turning the scoop: the wrist must not wander off
            if left <= dist + 0.05:
                return trial
        elif left < dist - 0.005:
            return trial
    return None


# ---------------------------------------------------------------- free drag: pull a joint, the others follow

def _tip_solve(cfg, pose, tip_xy, wrist_solver):
    """Put the scoop tip at `tip_xy`. The scoop keeps its present direction when it can; otherwise it turns as little
    as needed. `wrist_solver(pose, wrist_xy, scoop_abs_deg)` places the start of the scoop link."""
    length = cfg['link_lengths_cm'][2]
    now = link_angles(cfg, pose)[2]
    best = None
    for turn in range(-180, 181, 2):
        aim = now + turn
        wrist = (tip_xy[0] - length * math.cos(math.radians(aim)), tip_xy[1] - length * math.sin(math.radians(aim)))
        trial = wrist_solver(pose, wrist, aim)
        tx, ty = joint_points(cfg, trial)[3]
        cost = math.hypot(tx - tip_xy[0], ty - tip_xy[1]) + 0.01 * abs(turn)
        if best is None or cost < best[0]:
            best = (cost, trial)
    return best[1]


def free_drag(cfg, angles, targets):
    """New servo angles for fingers holding joint circles. `targets`: {joint: (x_cm, y_cm)}, joint 1 = end of the
    shoulder link, 2 = end of the elbow link, 3 = scoop tip. Servo limits always apply.

    Joint 1 only turns about the base (the shoulder servo alone moves it). Joints 2 and 3 can be pulled to any point
    in reach: the joints before them bend as needed, unless another finger is holding one of those."""
    pose = list(angles)
    if 1 in targets:
        pose[1] = angle_for_drag(cfg, pose, 1, targets[1])
        if 2 in targets:
            pose[2] = angle_for_drag(cfg, pose, 2, targets[2])
        elif 3 in targets:                              # shoulder held: elbow and scoop reach for the tip
            def from_elbow(p, wrist, aim):
                trial = list(p)
                trial[2] = angle_for_drag(cfg, trial, 2, wrist)
                trial[3] = _servo_for(cfg, 2, aim - link_angles(cfg, trial)[1], p[3])
                return trial
            return _tip_solve(cfg, pose, targets[3], from_elbow)
    elif 2 in targets:
        pose = solve_wrist(cfg, pose, targets[2])
    elif 3 in targets:
        return _tip_solve(cfg, pose, targets[3], lambda p, wrist, aim: solve_wrist(cfg, p, wrist, aim))
    if 3 in targets:
        pose[3] = angle_for_drag(cfg, pose, 3, targets[3])
    return pose
