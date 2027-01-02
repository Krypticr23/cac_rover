"""A model of the arm ESP32's serial behaviour (wire format of ESP32_2_Sensors_Servos.ino), used by --demo and the tests.

It speaks to ArmController through the same SerialLink code path as a real board, via a fake serial port.
"""
import threading
import time


class SimArmBoard:
    HOME = [135, 135, 200, 135, 90]
    MIN = [45, 16, 30, 40, 0]
    MAX = [225, 180, 260, 250, 180]
    RANGE = [270, 270, 270, 270, 180]

    def __init__(self, limits_confirmed=True):
        self.confirmed = limits_confirmed
        self.cur = [float(x) for x in self.HOME]
        self.tgt = list(self.cur)
        self.mode = 'LOCKED'
        self.attached = False
        self.slew = 40.0
        self.last_j = 0
        self.rx = b''
        self.out = b''
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self.last_tick = self.t0
        self.last_cur = self.last_arm = 0.0

    def _emit(self, text):
        self.out += (text + '\n').encode()

    def _seq_ok(self, q):
        if q <= self.last_j:
            return False
        self.last_j = q
        return True

    def write(self, data):
        with self.lock:
            self.rx += data
            while b'\n' in self.rx:
                line, self.rx = self.rx.split(b'\n', 1)
                self._parse(line.decode(errors='ignore').strip())
        return len(data)

    def _parse(self, s):
        try:
            if s == 'HELLO,1':
                self._emit('HELLO_ACK,1,ESP32_MECHANISM,2')
            elif s.startswith('JOINTS,'):
                v = [int(x) for x in s.split(',')[1:]]
                if len(v) != 6:
                    self._emit('NACKJ,0,FORMAT')
                elif self._seq_ok(v[0]):
                    if not self.confirmed:
                        self._emit('NACKJ,%d,LIMITS_NOT_CONFIRMED' % v[0])
                    elif any(x < 0 or x > self.RANGE[i] * 10 for i, x in enumerate(v[1:])):
                        self._emit('NACKJ,%d,BAD_ANGLE' % v[0])
                    else:
                        if not self.attached:
                            self.attached = True
                        self.tgt = [min(self.MAX[i], max(self.MIN[i], v[i + 1] / 10.0)) for i in range(5)]
                        self.mode = 'MOVING'
            elif s.startswith('SPEED,'):
                q, d = [int(x) for x in s.split(',')[1:3]]
                if self._seq_ok(q):
                    self.slew = max(5.0, min(120.0, d / 10.0))
            elif s.startswith('HOLD,'):
                if self._seq_ok(int(s[5:])):
                    self.tgt = list(self.cur)
                    if self.mode == 'MOVING':
                        self.mode = 'HOLD'
            elif s.startswith('RELAX,'):
                if self._seq_ok(int(s[6:])) and self.attached:
                    self.attached = False
                    self.mode = 'RELAXED'
            else:
                self._emit('ERR,UNKNOWN_COMMAND')
        except ValueError:
            self._emit('ERR,PARSE')

    def tick(self):
        with self.lock:
            now = time.monotonic()
            dt = min(0.1, now - self.last_tick)
            self.last_tick = now
            if self.attached:
                done = True
                for i in range(5):
                    d = self.tgt[i] - self.cur[i]
                    step = self.slew * dt
                    if abs(d) <= step:
                        self.cur[i] = self.tgt[i]
                    else:
                        self.cur[i] += step if d > 0 else -step
                        done = False
                if done and self.mode in ('MOVING',):
                    self.mode = 'IDLE'
            if now - self.last_cur >= 0.02:
                self.last_cur = now
                self._emit('CUR,%d,300,200,1100,12300' % int((now - self.t0) * 1000))
            if now - self.last_arm >= 0.05:
                self.last_arm = now
                self._emit('ARM,%d,%s,%s' % (self.last_j, self.mode, ','.join(str(int(c * 10)) for c in self.cur)))


class SimSerial:
    """Just enough of pyserial.Serial for SerialLink."""

    def __init__(self, board):
        self.b = board

    def write(self, data):
        return self.b.write(data)

    def reset_input_buffer(self):
        with self.b.lock:
            self.b.out = b''

    def read(self, n=1):
        end = time.monotonic() + 0.05
        while time.monotonic() < end:
            self.b.tick()
            with self.b.lock:
                if self.b.out:
                    data, self.b.out = self.b.out[:n], self.b.out[n:]
                    return data
            time.sleep(0.002)
        return b''

    def close(self):
        pass


def sim_link_kwargs(board):
    """Arguments for ArmController that make it talk to `board` instead of a real port."""
    return {'opener': lambda port, baud: SimSerial(board), 'port_lister': lambda: ['sim://arm']}
