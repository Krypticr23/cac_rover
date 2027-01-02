"""Serial protocol helpers for the two rover ESP32 boards.

Pure Python: no ROS, no serial port. Everything here is unit-tested in test/test_protocol.py.

Boards (firmware in Rover_Esp32/):
    ESP32 #1  ESP32_1_Drive            HELLO_ACK name ESP32_ROVER      (motors, encoders, RC)
    ESP32 #2  ESP32_2_Sensors_Servos   HELLO_ACK name ESP32_MECHANISM  (arm servos, current/voltage)

Lines are ASCII, comma separated, ending in '\\n'. Board #2 takes joint angles in tenths of a degree
and wants a strictly increasing sequence number on JOINTS / SPEED / HOLD / RELAX.
"""
import math

DRIVE_IDENT = 'ESP32_ROVER'
MECH_IDENT = 'ESP32_MECHANISM'

# Wheel order on the wire (ENC line) and in every ROS message: FL, FR, RL, RR.
WHEEL_FL, WHEEL_FR, WHEEL_RL, WHEEL_RR = 0, 1, 2, 3
WHEEL_NAMES = ('FL', 'FR', 'RL', 'RR')

SERVO_COUNT = 5

# Arm states reported by ESP32 #2 in its ARM line.
ARM_LOCKED, ARM_IDLE, ARM_MOVING, ARM_HOLD, ARM_RELAXED = 'LOCKED', 'IDLE', 'MOVING', 'HOLD', 'RELAXED'
ARM_STATES = (ARM_LOCKED, ARM_IDLE, ARM_MOVING, ARM_HOLD, ARM_RELAXED)
ARM_ATTACHED_STATES = (ARM_IDLE, ARM_MOVING, ARM_HOLD)      # servos are powered and driven


# ---------------------------------------------------------------- parsing

def _split(line, prefix, count):
    parts = line.strip().split(',')
    if parts[0] != prefix or len(parts) != count:
        return None
    return parts


def _ints(values):
    try:
        return [int(v) for v in values]
    except ValueError:
        return None


def _floats(values):
    try:
        out = [float(v) for v in values]
    except ValueError:
        return None
    return out


def parse_hello_ack(line):
    """`HELLO_ACK,1,ESP32_ROVER,2` -> (protocol, name, version) or None."""
    parts = line.strip().split(',')
    if len(parts) < 3 or parts[0] != 'HELLO_ACK':
        return None
    version = parts[3] if len(parts) > 3 else ''
    return parts[1], parts[2], version


def parse_enc(line):
    """`ENC,ts_ms,c0,c1,c2,c3` -> (ts_ms, (c0, c1, c2, c3)) or None."""
    parts = _split(line, 'ENC', 6)
    vals = _ints(parts[1:]) if parts else None
    if vals is None or vals[0] < 0:
        return None
    return vals[0], tuple(vals[1:])


def parse_rc(line):
    """`RC,ch5,left,right` -> (ch5, left, right) or None."""
    parts = _split(line, 'RC', 4)
    vals = _ints(parts[1:]) if parts else None
    return tuple(vals) if vals else None


def parse_drive_ack(line):
    """`ACK,DRIVE,seq,left,right` -> (seq, left, right) or None."""
    parts = line.strip().split(',')
    if len(parts) != 5 or parts[0] != 'ACK' or parts[1] != 'DRIVE':
        return None
    vals = _ints(parts[2:])
    return tuple(vals) if vals else None


def parse_err(line):
    """`ERR,CODE` -> 'CODE' or None."""
    parts = line.strip().split(',', 1)
    if len(parts) != 2 or parts[0] != 'ERR':
        return None
    return parts[1]


def parse_caps(line):
    """`CAPS,hw=v2,enc=1,enc_hz=50,pcnt=4` -> {'hw': 'v2', 'enc': '1', ...} or None."""
    parts = line.strip().split(',')
    if len(parts) < 2 or parts[0] != 'CAPS':
        return None
    return dict(p.split('=', 1) for p in parts[1:] if '=' in p)


def parse_cur(line):
    """`CUR,ts_ms,left_mA,right_mA,total_mA,mV` -> dict or None.

    Amps are returned (the board sends mA); `arm_a` is the arm's share, total - left - right (never negative),
    the same figure the board uses for its own over-current stop. `volts` is the supply voltage.
    """
    parts = _split(line, 'CUR', 6)
    vals = _ints(parts[1:]) if parts else None
    if vals is None:
        return None
    ts, left, right, total, mv = vals
    return {'ts_ms': ts, 'left_a': left / 1000.0, 'right_a': right / 1000.0, 'total_a': total / 1000.0,
            'arm_a': max(0.0, (total - left - right) / 1000.0), 'volts': mv / 1000.0}


def parse_arm(line):
    """`ARM,jseq,state,a1..a5` -> (jseq, state, (deg1..deg5)) or None. Angles in degrees."""
    parts = line.strip().split(',')
    if len(parts) != 3 + SERVO_COUNT or parts[0] != 'ARM' or parts[2] not in ARM_STATES:
        return None
    vals = _ints([parts[1]] + parts[3:])
    if vals is None:
        return None
    return vals[0], parts[2], tuple(v / 10.0 for v in vals[1:])


def parse_ovl(line):
    """`OVL,reason,arm_mA` -> (reason, arm_a) or None."""
    parts = _split(line, 'OVL', 3)
    vals = _ints(parts[2:]) if parts else None
    if not vals:
        return None
    return parts[1], vals[0] / 1000.0


def parse_nackj(line):
    """`NACKJ,seq,CODE` -> (seq, code) or None. Codes: LIMITS_NOT_CONFIRMED, FORMAT, BAD_ANGLE."""
    parts = _split(line, 'NACKJ', 3)
    vals = _ints(parts[1:2]) if parts else None
    if not vals:
        return None
    return vals[0], parts[2]


# ---------------------------------------------------------------- command builders

def cmd_drive(seq, left, right):
    return 'DRIVE,%d,%d,%d' % (seq, max(-255, min(255, int(left))), max(-255, min(255, int(right))))


def cmd_stop(seq):
    return 'STOP,%d' % seq


def cmd_joints(seq, degrees):
    """Move all five servos. `degrees` are 5 angles in degrees (sent as tenths, clamped to 0..270).

    The four arm servos are 270-degree servos; the board checks each servo's own range and clamps to its limits."""
    values = list(degrees)
    if len(values) != SERVO_COUNT:
        raise ValueError('expected %d servo angles, got %d' % (SERVO_COUNT, len(values)))
    tenths = [int(round(max(0.0, min(270.0, float(d))) * 10.0)) for d in values]
    return 'JOINTS,%d,%s' % (seq, ','.join(str(v) for v in tenths))


def cmd_speed(seq, dps):
    """Servo slew limit in degrees per second (the board clamps it to 5..120)."""
    return 'SPEED,%d,%d' % (seq, int(round(float(dps) * 10.0)))


def cmd_hold(seq):
    """Freeze the servos where they are (they keep holding)."""
    return 'HOLD,%d' % seq


def cmd_relax(seq):
    """Stop driving the servos (the arm goes limp)."""
    return 'RELAX,%d' % seq


# ---------------------------------------------------------------- drive maths

def ticks_per_meter(motor_cpr, gear_ratio, wheel_diameter):
    """Encoder ticks per metre of travel (4x quadrature decoding)."""
    if motor_cpr <= 0 or gear_ratio <= 0 or wheel_diameter <= 0:
        raise ValueError('motor_cpr, gear_ratio and wheel_diameter must be positive')
    return (motor_cpr * 4.0 * gear_ratio) / (math.pi * wheel_diameter)


def twist_to_pwm(lin_x, ang_z, track_width=0.66, max_wheel_speed=0.42, max_pwm=120, min_pwm=80):
    """Convert a Twist (m/s, rad/s) into differential PWM (left, right), each in -255..255.

    The faster wheel is scaled to `max_wheel_speed`, so gentle arcs keep their curvature.
    A non-zero command is lifted above the motor dead band (`min_pwm`) and capped at `max_pwm`.
    Non-finite or invalid input returns (0, 0).
    """
    if not (math.isfinite(lin_x) and math.isfinite(ang_z)):
        return 0, 0
    if not (math.isfinite(track_width) and math.isfinite(max_wheel_speed)):
        return 0, 0
    if track_width <= 0.0 or max_wheel_speed <= 0.0 or max_pwm <= 0:
        return 0, 0

    max_pwm = min(255, int(max_pwm))
    min_pwm = max(0, min(max_pwm, int(min_pwm)))

    v_left = lin_x - ang_z * (track_width * 0.5)
    v_right = lin_x + ang_z * (track_width * 0.5)
    scale = max(1.0, abs(v_left) / max_wheel_speed, abs(v_right) / max_wheel_speed)
    v_left /= scale
    v_right /= scale

    raw_left = v_left / max_wheel_speed * 255.0
    raw_right = v_right / max_wheel_speed * 255.0
    peak = max(abs(raw_left), abs(raw_right))
    if peak < 1e-3 * 255.0 / max_wheel_speed:
        return 0, 0

    gain = 1.0
    if min_pwm > 0 and peak < min_pwm:
        gain = min_pwm / peak
    if peak * gain > max_pwm:
        gain = max_pwm / peak
    return int(round(raw_left * gain)), int(round(raw_right * gain))


class DiffDriveOdom:
    """Dead-reckoning pose from the four wheel encoders (skid steer: left/right averaged)."""

    def __init__(self, ticks_per_m, track_width, signs=(1, 1, 1, 1), max_delta_ticks=5000):
        if ticks_per_m <= 0 or track_width <= 0:
            raise ValueError('ticks_per_m and track_width must be positive')
        self.ticks_per_m = float(ticks_per_m)
        self.track_width = float(track_width)
        self.signs = tuple(signs)            # per wheel FL, FR, RL, RR: +1 or -1
        self.max_delta_ticks = int(max_delta_ticks)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self._prev_ts = None
        self._prev_counts = None

    def reset_reference(self):
        """Forget the last encoder sample (after a reconnect or board reset). Keeps the pose."""
        self._prev_ts = None
        self._prev_counts = None
        self.vx = 0.0
        self.wz = 0.0

    def update(self, ts_ms, counts):
        """Integrate one `ENC` sample. Returns True if the pose was updated."""
        if len(counts) != 4:
            return False
        if self._prev_ts is None:
            self._prev_ts = ts_ms
            self._prev_counts = tuple(counts)
            return False

        dt = (ts_ms - self._prev_ts) * 1e-3
        deltas = [(counts[i] - self._prev_counts[i]) * self.signs[i] for i in range(4)]
        self._prev_ts = ts_ms
        self._prev_counts = tuple(counts)

        # Board reboot (time went backwards) or a long gap: skip this sample.
        if dt <= 0.0 or dt > 1.0:
            self.vx = 0.0
            self.wz = 0.0
            return False
        # Corrupted sample (impossible jump in one interval).
        if self.max_delta_ticks > 0 and any(abs(d) > self.max_delta_ticks for d in deltas):
            self.vx = 0.0
            self.wz = 0.0
            return False

        left = 0.5 * (deltas[WHEEL_FL] + deltas[WHEEL_RL]) / self.ticks_per_m
        right = 0.5 * (deltas[WHEEL_FR] + deltas[WHEEL_RR]) / self.ticks_per_m
        d_center = 0.5 * (left + right)
        d_theta = (right - left) / self.track_width
        mid = self.yaw + 0.5 * d_theta

        self.x += d_center * math.cos(mid)
        self.y += d_center * math.sin(mid)
        self.yaw = math.atan2(math.sin(self.yaw + d_theta), math.cos(self.yaw + d_theta))
        self.vx = d_center / dt
        self.wz = d_theta / dt
        return True
