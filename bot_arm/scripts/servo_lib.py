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


def load_config(config_dir=None):
    config_dir = config_dir or default_config_dir()
    with open(os.path.join(config_dir, 'servos.yaml')) as f:
        cfg = yaml.safe_load(f)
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
        half = self.range / 2
        # joint angles the servo can physically reach with this trim/direction
        lo, hi = sorted(((-half - self.trim) * self.direction, (half - self.trim) * self.direction))
        self.min_deg = max(float(c.get('min_deg', lo)), lo)
        self.max_deg = min(float(c.get('max_deg', hi)), hi)

    def clamp(self, joint_deg):
        return min(max(joint_deg, self.min_deg), self.max_deg)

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


BACKENDS = {'none': NoBackend, 'serial': SerialBackend, 'pca9685': PCA9685Backend}
