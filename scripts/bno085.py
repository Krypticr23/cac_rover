#!/usr/bin/env python3
"""
BNO085 on the Jetson's I2C pins -> /bno/imu (sensor_msgs/Imu). Reads only, nothing moves.

    python3 scripts/bno085.py --ros-args -p bus:=7 -p address:=74       # 74 = 0x4A, 75 = 0x4B
    python3 scripts/bno_check.py                                        # against the RealSense gyro

bus: 7 is the Orin Nano dev kit's header pins 3 (SDA) / 5 (SCL); pins 27 / 28 are bus 1.
Needs no library, only read/write access to /dev/i2c-<bus> (group i2c).

orientation       game rotation vector: gyro + accelerometer, NO compass (motors and steel
                  bend a magnetometer's heading). Heading starts at an arbitrary value and
                  starts again if the chip resets ("resets" in /bno/status): use changes of
                  heading, never its absolute value.
angular_velocity  calibrated gyro, rad/s. Both in the chip's own axes (frame bno_link).
Not used by the EKF: that waits until bno_check.py shows it beats the RealSense gyro.
"""
import fcntl
import json
import math
import os
import struct
import time

I2C_SLAVE = 0x0703
GYRO, GAME_RV = 0x02, 0x08
# report id -> length in bytes, the ones that can turn up on the input channel
LENGTH = {0x01: 10, GYRO: 10, 0x03: 10, 0x04: 10, 0x05: 14, 0x06: 10, GAME_RV: 12, 0xFB: 5, 0xFA: 5}


class I2C:
    def __init__(self, bus, address):
        self.fd = os.open(f'/dev/i2c-{bus}', os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, address)

    def read(self, n):
        return os.read(self.fd, n)

    def write(self, b):
        os.write(self.fd, b)


class BNO085:
    """The chip's SHTP protocol (CEVA SH-2) over anything with read(n) / write(bytes)."""

    def __init__(self, io, rate=100.0, sleep=time.sleep):
        self.io, self.sleep = io, sleep
        self.period_us = int(1e6 / rate)
        self.seq = [0] * 6
        self.resets = 0
        self.quat = self.gyro = None         # (x, y, z, w), (x, y, z) rad/s
        self.accuracy = 0                    # 0 unreliable .. 3 high

    def send(self, channel, payload):
        self.io.write(struct.pack('<HBB', len(payload) + 4, channel, self.seq[channel]) + bytes(payload))
        self.seq[channel] = (self.seq[channel] + 1) & 0xFF

    def packet(self):
        """(channel, payload), or None when the chip has nothing to say."""
        n = struct.unpack('<H', self.io.read(4)[:2])[0]
        if n == 0xFFFF:
            raise OSError('bus reads all ones: no chip at this address, or it is resetting')
        n &= 0x7FFF
        if n <= 4:
            return None
        if n > 1024:
            raise OSError(f'impossible packet length {n}')
        b = self.io.read(n)                  # the header comes again, then the payload
        if (struct.unpack('<H', b[:2])[0] & 0x7FFF) != n:
            raise OSError('packet header changed between reads')
        return b[2], b[4:]

    def start(self):
        self.seq = [0] * 6
        self.send(1, [1])                    # executable channel: reset
        self.sleep(0.3)
        for _ in range(20):                  # its advertisement and boot messages
            if self.packet() is None:
                break
            self.sleep(0.005)
        self.enable()

    def enable(self):
        for rid in (GAME_RV, GYRO):
            self.send(2, struct.pack('<BBBHIII', 0xFD, rid, 0, 0, self.period_us, 0, 0))
            self.sleep(0.01)

    def poll(self):
        """Read one packet; True if it held a new orientation."""
        p = self.packet()
        if p is None:
            return False
        ch, b = p
        if ch == 1 and b[:1] == b'\x01':     # "reset complete": brown-out or our own reset
            self.resets += 1
            self.quat = self.gyro = None
            self.enable()
            return False
        if ch not in (3, 4):
            return False
        i, new = 0, False
        while i < len(b):
            n = LENGTH.get(b[i])
            if n is None or i + n > len(b):
                break
            if b[i] == GAME_RV:
                q = [v / 16384.0 for v in struct.unpack_from('<4h', b, i + 4)]
                m = math.sqrt(sum(v * v for v in q))
                if 0.9 < m < 1.1:
                    self.quat, self.accuracy, new = tuple(v / m for v in q), b[i + 2] & 3, True
            elif b[i] == GYRO:
                self.gyro = tuple(v / 512.0 for v in struct.unpack_from('<3h', b, i + 4))
            i += n
        return new


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    class BnoNode(Node):
        def __init__(self):
            super().__init__('bno085')
            p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
            self.bus, self.addr = p('bus', 7), p('address', 0x4A)
            self.frame, self.rate = p('frame_id', 'bno_link'), float(p('rate', 100.0))
            self.pub = self.create_publisher(Imu, '/bno/imu', 50)
            self.stat = self.create_publisher(String, '/bno/status', 10)
            self.dev, self.t_data, self.t_try, self.n, self.errors, self.resets = None, 0.0, -9.0, 0, 0, 0
            self.create_timer(0.5 / self.rate, self.tick)
            self.create_timer(1.0, self.status)

        def tick(self):
            t = time.monotonic()
            if self.dev is None:
                if t - self.t_try < 2.0:
                    return
                self.t_try = t
                try:
                    dev = BNO085(I2C(self.bus, self.addr), self.rate)
                    dev.start()
                except OSError as e:
                    self.get_logger().warn(f'/dev/i2c-{self.bus} 0x{self.addr:02x}: {e}; trying again',
                                           throttle_duration_sec=10.0)
                    return
                self.dev, self.t_data = dev, time.monotonic()
                return
            try:
                new = self.dev.poll()
            except OSError as e:
                self.errors += 1
                self.get_logger().warn(f'I2C: {e}', throttle_duration_sec=5.0)
                new = False
            if new and self.dev.gyro is not None:
                self.t_data = t
                self.n += 1
                m = Imu()
                m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), self.frame
                o, w = m.orientation, m.angular_velocity
                o.x, o.y, o.z, o.w = self.dev.quat
                w.x, w.y, w.z = self.dev.gyro
                m.orientation_covariance[0] = m.orientation_covariance[4] = m.orientation_covariance[8] = 1e-3
                for k in (0, 4, 8):
                    m.angular_velocity_covariance[k] = 1e-4
                m.linear_acceleration_covariance[0] = -1.0      # not provided
                self.pub.publish(m)
            elif t - self.t_data > 1.0:
                self.get_logger().warn('no data for 1 s: restarting the chip')
                self.resets += self.dev.resets + 1
                os.close(self.dev.io.fd)
                self.dev = None

        def status(self):
            self.stat.publish(String(data=json.dumps({
                'connected': self.dev is not None, 'hz': self.n, 'i2c_errors': self.errors,
                'resets': self.resets + (self.dev.resets if self.dev else 0),
                'accuracy': self.dev.accuracy if self.dev else None})))
            self.n = 0

    rclpy.init()
    try:
        rclpy.spin(BnoNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
