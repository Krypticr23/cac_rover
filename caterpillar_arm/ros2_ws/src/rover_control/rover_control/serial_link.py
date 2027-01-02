"""Reconnecting serial link to one ESP32 board (no ROS inside; tested with a fake port).

The link runs its own thread:
  * finds the board: a fixed port, or `auto` = ask every serial port `HELLO,1` and keep the
    one whose `HELLO_ACK` carries the expected name (ESP32_ROVER / ESP32_MECHANISM);
  * reads lines and queues them as (monotonic_time, text);
  * queues '@CONNECTED' / '@DISCONNECTED' markers so the node can react in its own thread;
  * if the board goes silent, or the cable is pulled, it drops the port and reconnects.
"""
import glob
import os
import queue
import threading
import time

from rover_control.protocol import parse_hello_ack

CONNECTED = '@CONNECTED'
DISCONNECTED = '@DISCONNECTED'


def list_serial_ports():
    """Stable /dev/serial/by-id names first, then raw device nodes, without duplicates."""
    found = []
    seen = set()
    patterns = ('/dev/serial/by-id/*', '/dev/ttyUSB*', '/dev/ttyACM*')
    for pattern in patterns:
        for path in sorted(glob.glob(pattern)):
            real = os.path.realpath(path)
            if real not in seen:
                seen.add(real)
                found.append(path)
    return found


def open_serial(port, baud):
    """Open without toggling DTR/RTS (that would reset the ESP32) and without sharing the port."""
    import serial
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.05
    ser.write_timeout = 0.2
    ser.dtr = False
    ser.rts = False
    if os.name == 'posix':
        ser.exclusive = True         # a second bridge probing this port gets an error instead
    ser.open()
    return ser


class SerialLink:
    def __init__(self, port='auto', baud=115200, ident='', opener=open_serial,
                 port_lister=list_serial_ports, silence_timeout=2.0, handshake_timeout=2.5,
                 retry_period=1.0):
        self.port_setting = port
        self.baud = baud
        self.ident = ident
        self.silence_timeout = silence_timeout
        self.handshake_timeout = handshake_timeout
        self.retry_period = retry_period
        self._opener = opener
        self._lister = port_lister

        self.rx = queue.Queue(maxsize=2000)
        self.connected = False
        self.port = ''
        self.board_name = ''
        self.last_error = 'not started'
        self.drop_reason = ''            # why the previous connection ended
        self.last_rx = 0.0
        self.connect_count = 0

        self._ser = None
        self._write_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    # -------------------------------------------------------------- public

    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name='serial-link', daemon=True)
            self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._close_port()

    def send(self, line):
        """Send one line. Returns False if the board is not connected or the write failed."""
        ser = self._ser
        if ser is None or not self.connected:
            return False
        try:
            with self._write_lock:
                ser.write((line + '\n').encode('ascii'))
            return True
        except Exception as exc:          # port vanished, write timeout, ...
            self._drop('write failed: %s' % exc)
            return False

    def age(self):
        """Seconds since the last byte from the board, or None if never."""
        return None if self.last_rx == 0.0 else time.monotonic() - self.last_rx

    # -------------------------------------------------------------- internals

    def _put(self, text):
        item = (time.monotonic(), text)
        try:
            self.rx.put_nowait(item)
        except queue.Full:
            try:
                self.rx.get_nowait()        # drop the oldest line, keep the newest
            except queue.Empty:
                pass
            self.rx.put_nowait(item)

    def _close_port(self):
        ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _drop(self, reason):
        was_connected = self.connected
        self.connected = False
        self.last_error = reason
        self.drop_reason = reason
        self._close_port()
        if was_connected:
            self._put(DISCONNECTED)

    def _candidates(self):
        if self.port_setting and self.port_setting != 'auto':
            return [self.port_setting]
        return list(self._lister())

    def _handshake(self, ser):
        """Send HELLO,1 until HELLO_ACK arrives. Returns the board name, or None."""
        deadline = time.monotonic() + self.handshake_timeout
        next_hello = 0.0
        buf = b''
        while time.monotonic() < deadline and not self._stop.is_set():
            if time.monotonic() >= next_hello:
                ser.write(b'HELLO,1\n')
                next_hello = time.monotonic() + 0.5
            chunk = ser.read(256)
            if chunk:
                buf += chunk
                while b'\n' in buf:
                    raw, buf = buf.split(b'\n', 1)
                    ack = parse_hello_ack(raw.decode('ascii', errors='ignore'))
                    if ack:
                        return ack[1]
        return None

    def _connect(self):
        candidates = self._candidates()
        if not candidates:
            self.last_error = 'no serial ports found'
            return False
        errors = []
        for port in candidates:
            try:
                ser = self._opener(port, self.baud)
            except Exception as exc:
                errors.append('%s: %s' % (os.path.basename(port), exc))
                continue
            try:
                try:
                    ser.reset_input_buffer()
                except Exception:
                    pass
                name = self._handshake(ser)
            except Exception as exc:
                name = None
                errors.append('%s: %s' % (os.path.basename(port), exc))
            if name is None:
                errors.append('%s: no HELLO_ACK' % os.path.basename(port))
            elif self.ident and self.ident not in name:
                errors.append('%s: is %s, not %s' % (os.path.basename(port), name, self.ident))
            else:
                self._ser = ser
                self.port = port
                self.board_name = name
                self.last_rx = time.monotonic()
                self.connected = True
                self.connect_count += 1
                self.last_error = ''
                self._put(CONNECTED)
                return True
            try:
                ser.close()
            except Exception:
                pass
        self.last_error = '; '.join(errors) if errors else 'no board answered'
        return False

    def _run(self):
        buf = b''
        while not self._stop.is_set():
            if self._ser is None:
                buf = b''
                if not self._connect():
                    self._stop.wait(self.retry_period)
                continue
            try:
                data = self._ser.read(256)
            except Exception as exc:
                self._drop('read failed: %s' % exc)
                continue
            now = time.monotonic()
            if data:
                self.last_rx = now
                buf += data
                if len(buf) > 8192:
                    buf = b''                       # no newline for 8 kB: noise, start over
                while b'\n' in buf:
                    raw, buf = buf.split(b'\n', 1)
                    text = raw.decode('ascii', errors='ignore').strip()
                    if text:
                        self._put(text)
            elif now - self.last_rx > self.silence_timeout:
                self._drop('board silent for %.1f s' % (now - self.last_rx))
            else:
                time.sleep(0.005)       # real ports block in read(); this only matters for fakes
