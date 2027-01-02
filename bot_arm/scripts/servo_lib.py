"""Shared by servo_driver.py, arm_cli.py and arm_gui.py: config loading, the
joint-angle -> pulse mapping and the hardware backends. No ROS in here."""
import copy
import os
import threading
import time

import yaml

ARM_JOINTS = ['arm_yaw', 'arm_shoulder', 'arm_elbow', 'arm_wrist']


def default_config_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('bot_arm'), 'config')
    except Exception:  # running from the source tree
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')


def calib_path(config_dir):
    # With colcon --symlink-install this resolves into the source tree, so
    # trims land in git-tracked config/calibration.yaml.
    return os.path.realpath(os.path.join(config_dir, 'calibration.yaml'))


def _merge(a, b):
    out = copy.deepcopy(a)
    for k, v in (b or {}).items():
        out[k] = _merge(out.get(k, {}), v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load_config(config_dir=None, profile=None):
    """servos.yaml, then profile_<name>.yaml (profile, else $BOT_ARM_PROFILE: the driver and
    the mission must agree on the poses), then calibration.yaml."""
    config_dir = config_dir or default_config_dir()
    with open(os.path.join(config_dir, 'servos.yaml')) as f:
        cfg = yaml.safe_load(f)
    profile = profile or os.environ.get('BOT_ARM_PROFILE', '')
    if profile:
        with open(os.path.join(config_dir, f'profile_{profile}.yaml')) as f:
            cfg = _merge(cfg, yaml.safe_load(f))
    cp = calib_path(config_dir)
    if os.path.exists(cp):
        with open(cp) as f:
            cfg = _merge(cfg, yaml.safe_load(f) or {})
    servos = {}
    for name, s in cfg['servos'].items():
        servos[name] = Servo(name, _merge(cfg.get('pulse', {}), s))
    cfg['servo_objs'] = servos
    return cfg


def load_calibration(config_dir=None):
    cp = calib_path(config_dir or default_config_dir())
    if os.path.exists(cp):
        with open(cp) as f:
            data = yaml.safe_load(f) or {}
    else:
        data = {}
    data.setdefault('servos', {})
    data.setdefault('poses', {})
    return data


def save_calibration(data, config_dir=None):
    cp = calib_path(config_dir or default_config_dir())
    with open(cp, 'w') as f:
        f.write('# Written by arm_cli.py (trim / flip / save-pose). Overrides servos.yaml.\n')
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None)
    return cp


class Servo:
    def __init__(self, name, c):
        self.name = name
        self.channel = int(c['channel'])
        self.direction = 1 if float(c.get('direction', 1)) >= 0 else -1
        self.trim = float(c.get('trim_deg', 0.0))
        self.min_us = float(c.get('min_us', 500))
        self.max_us = float(c.get('max_us', 2500))
        self.range = float(c.get('range_deg', 270))
        t = c.get('torque_kgcm')
        self.torque_rating = float(t) if t else None
        self.zero_at = c.get('zero_at')     # esp32_arm: the board's servo angle at joint 0
        half = self.range / 2
        if self.zero_at is not None:
            self.min_deg, self.max_deg = float(c['min_deg']), float(c['max_deg'])
            return
        # joint angles the servo can physically reach with this trim/direction
        lo, hi = sorted(((-half - self.trim) * self.direction, (half - self.trim) * self.direction))
        self.min_deg = max(float(c.get('min_deg', lo)), lo)
        self.max_deg = min(float(c.get('max_deg', hi)), hi)

    def clamp(self, joint_deg):
        return min(max(joint_deg, self.min_deg), self.max_deg)

    def to_board(self, joint_deg):
        """Joint degrees -> the arm board's servo degrees (0..270)."""
        return float(self.zero_at) + self.direction * self.clamp(joint_deg) + self.trim

    def from_board(self, servo_deg):
        return (servo_deg - self.trim - float(self.zero_at)) * self.direction

    def to_us(self, joint_deg):
        """Joint degrees (URDF convention) -> pulse width in microseconds."""
        servo = self.direction * self.clamp(joint_deg) + self.trim
        half = self.range / 2
        servo = min(max(servo, -half), half)       # never past the servo's own travel
        centre = (self.min_us + self.max_us) / 2
        return int(round(centre + servo * (self.max_us - self.min_us) / self.range))


# ---------------------------------------------------------------- backends
class NoBackend:
    """No hardware: only logs. For RViz and dry runs."""
    def __init__(self, cfg, log):
        self.log = log

    def write(self, channel, us):
        pass

    def off(self, channel):
        pass

    def close(self):
        pass


class SerialBackend:
    """ESP32 sketch firmware/servo_esp32: lines 'S,<ch>,<us>' and 'OFF,<ch>'."""
    def __init__(self, cfg, log):
        import serial
        c = cfg['serial']
        self.ser = serial.Serial(c['port'], int(c['baud']), timeout=0.05)
        self.lock = threading.Lock()
        time.sleep(2.0)            # ESP32 resets when the port opens
        self.ser.reset_input_buffer()
        self.ser.write(b'HELLO\n')
        log(f'serial servo board on {c["port"]}')

    def _send(self, line):
        with self.lock:
            self.ser.write((line + '\n').encode())

    def write(self, channel, us):
        self._send(f'S,{channel},{us}')

    def off(self, channel):
        self._send(f'OFF,{channel}')

    def close(self):
        self.ser.close()


class PCA9685Backend:
    """PCA9685 16-channel PWM board on the Jetson's I2C (pip install smbus2)."""
    MODE1, PRESCALE, LED0 = 0x00, 0xFE, 0x06

    def __init__(self, cfg, log):
        from smbus2 import SMBus
        c = cfg['pca9685']
        self.addr = int(c['address'])
        self.freq = float(c['freq_hz'])
        self.bus = SMBus(int(c['bus']))
        prescale = int(round(25e6 / (4096 * self.freq))) - 1
        self.bus.write_byte_data(self.addr, self.MODE1, 0x10)        # sleep
        self.bus.write_byte_data(self.addr, self.PRESCALE, prescale)
        self.bus.write_byte_data(self.addr, self.MODE1, 0x20)        # wake, auto-increment
        time.sleep(0.005)
        self.bus.write_byte_data(self.addr, self.MODE1, 0xA0)        # restart
        # all channels off until commanded
        for ch in range(16):
            self.off(ch)
        log(f'PCA9685 0x{self.addr:02x} on i2c-{c["bus"]} at {self.freq:g} Hz')

    def write(self, channel, us):
        ticks = int(round(us * self.freq * 4096 / 1e6))
        self.bus.write_i2c_block_data(self.addr, self.LED0 + 4 * channel,
                                      [0, 0, ticks & 0xFF, ticks >> 8])

    def off(self, channel):
        self.bus.write_i2c_block_data(self.addr, self.LED0 + 4 * channel, [0, 0, 0, 0x10])

    def close(self):
        self.bus.close()


class Esp32ArmBackend:
    """The team's arm board (sketch ESP32_2_Servos_Only): HELLO,1 / JOINTS / SPEED / HOLD /
    RELAX, one rising sequence number, ARM,seq,state,a1..a5 (deg x10) every 50 ms. The
    angles it reports are its own ramp, not a measurement.

    The first JOINTS after power-up makes all five servos JUMP to HOME_DEG."""
    ORDER = ARM_JOINTS

    def __init__(self, cfg, log, ser=None):
        c = cfg['esp32_arm']
        self.log, self.servos = log, cfg['servo_objs']
        self.home = [float(v) for v in c['home_deg']]
        self.gate_cfg = c.get('gate') or {}
        self.gate = self.home[4]
        self.speed = float(c.get('speed_dps', 60))
        self.port = c.get('port') or cfg['serial']['port']
        if ser is None:
            import serial
            ser = serial.Serial(self.port, int(c.get('baud', 115200)), timeout=0.05, write_timeout=0.5)
        self.ser = ser
        self.lock = threading.Lock()
        self.ident = self.state = None
        self.board = None                # the 5 angles the board reports
        self.seq, self.last_rx, self.refused = 0, 0.0, ''
        self.volts = None
        self.stop = False
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        end = time.time() + 6.0          # the ESP32 may reset when the port opens
        while time.time() < end and not (self.ident and self.board):
            self._raw('HELLO,1')
            time.sleep(0.25)
        if self.ident != 'ESP32_MECHANISM' or not self.board:
            self.close()
            raise RuntimeError(f'{self.port}: no arm board there (answer: {self.ident}). '
                               'Is it the drive board, or is Arm_GUI holding the port?')
        self._cmd('SPEED', int(round(self.speed * 10)))
        log(f'arm board on {self.port}, state {self.state}')

    # board -> us
    def _read(self):
        buf = b''
        while not self.stop:
            try:
                buf += self.ser.read(256) or b''
            except Exception as e:       # noqa: BLE001  unplugged
                if not self.stop:
                    self.refused = f'arm board lost: {e}'
                return
            *lines, buf = buf.split(b'\n')
            for ln in lines:
                self._line(ln.decode(errors='ignore').strip())

    def _line(self, s):
        f = s.split(',')
        try:
            if f[0] == 'HELLO_ACK':
                self.ident = f[2]
            elif f[0] == 'ARM' and len(f) == 8:
                angles = [int(v) / 10.0 for v in f[3:]]
                with self.lock:
                    self.seq = max(self.seq, int(f[1]))
                self.state, self.board, self.last_rx = f[2], angles, time.time()
            elif f[0] == 'NACKJ':
                self.refused = f'arm board refused: {f[2]}'
                self.log(self.refused)
            elif f[0] == 'CUR':
                self.volts = int(f[5]) / 1000.0
        except (ValueError, IndexError):
            pass

    # us -> board
    def _raw(self, line):
        try:
            self.ser.write((line + '\n').encode())
        except Exception as e:           # noqa: BLE001
            self.refused = f'arm board lost: {e}'

    def _cmd(self, name, *args):
        with self.lock:
            self.seq += 1
            self._raw(','.join([name, str(self.seq)] + [str(a) for a in args]))

    def error(self):
        if not self.refused and self.last_rx and time.time() - self.last_rx > 1.0:
            return 'arm board silent for more than 1 s'
        return self.refused

    def start_deg(self):
        """Joint angles the arm is at when it first moves: HOME_DEG after power-up or relax,
        else where the board says it is."""
        at = self.home if self.state in (None, 'LOCKED', 'RELAXED') else self.board
        return {n: self.servos[n].from_board(at[i]) for i, n in enumerate(self.ORDER)}

    def set_gate(self, is_open):
        """True if the gate angle is configured."""
        v = self.gate_cfg.get('open_deg' if is_open else 'closed_deg')
        if v is None:
            return False
        self.gate = min(max(float(v), 0.0), 180.0)
        return True

    def write_all(self, degs):
        a = [self.servos[n].to_board(degs[n]) for n in self.ORDER] + [self.gate]
        self._cmd('JOINTS', *[int(round(v * 10)) for v in a])

    def relax(self):
        self._cmd('RELAX')

    def off(self, channel):
        pass

    def close(self):
        if self.ident and self.state == 'MOVING':
            self._cmd('HOLD')            # stay up, not limp
        self.stop = True
        self.thread.join(timeout=0.5)
        self.ser.close()


BACKENDS = {'esp32_arm': Esp32ArmBackend, 'none': NoBackend, 'serial': SerialBackend, 'pca9685': PCA9685Backend}
