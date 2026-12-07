"""Collect timestamped, single-wheel velocity steps on the balance car bench."""

import argparse
import csv
import fcntl
import math
import os
import select
import signal
import struct
import subprocess
import termios
import time
import tty


PERIOD_NS = 20_000_000
RAD_PER_RPM = math.tau / 60
WHEELS = ((1, 'left'), (2, 'right'))
FIELDS = ('time_s', 'wheel', 'target_velocity_rad_s', 'measured_velocity_rad_s',
          'command_time_s', 'feedback_time_s', 'requested_velocity_rad_s', 'transaction_ms',
          'trial', 'amplitude_rad_s', 'stage', 'motor_id', 'target_raw', 'speed_raw',
          'current_raw', 'temperature_c', 'fault', 'accel_raw')


def crc8(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8c if crc & 1 else 0)
    return crc


class MotorBus:
    def __init__(self, fd):
        self.fd = fd
        self.pending = bytearray()

    def exchange(self, motor, opcode, payload, response, timeout_ms):
        body = bytes((motor, opcode)) + payload
        frame = body + bytes((crc8(body),))
        sent = time.monotonic_ns()
        if os.write(self.fd, frame) != len(frame):
            raise RuntimeError('short UART write')
        deadline = sent + timeout_ms * 1_000_000
        while (remaining := deadline - time.monotonic_ns()) > 0:
            if not select.select([self.fd], [], [], remaining / 1e9)[0]:
                break
            data = os.read(self.fd, 256)
            received = time.monotonic_ns()
            if not data:
                raise RuntimeError('UART EOF')
            self.pending.extend(data)
            while len(self.pending) >= 10:
                candidate = self.pending[:10]
                if candidate[0] not in (1, 2) or crc8(candidate[:9]) != candidate[9]:
                    del self.pending[0]
                    continue
                del self.pending[:10]
                if candidate[:2] == bytes((motor, response)):
                    return sent, received, candidate
        return sent, None, None

    def mode(self, motor, value, accepted):
        _, _, frame = self.exchange(motor, 0xa0, bytes((value,)) + bytes(6), 0xa1, 70)
        if frame is None or frame[2] not in accepted:
            raise RuntimeError(f'ID {motor} mode 0x{value:02x} not acknowledged: {frame}')
        time.sleep(.010)

    def disable(self, motor):
        self.mode(motor, 9, (0, 1, 2, 3, 9))

    def drive(self, motor, raw, accel):
        payload = struct.pack('>h', raw) + bytes((0, 0, accel, 0, 0))
        return self.exchange(motor, 0x64, payload, 0x65, 55)

    def arm_speed(self, motor):
        self.mode(motor, 16, (0, 1, 2, 3, 16))
        self.mode(motor, 1, (1,))
        self.drive(motor, 0, 0)
        self.mode(motor, 8, (1, 8))
        self.mode(motor, 2, (2,))
        _, _, frame = self.exchange(motor, 0x75, bytes(7), 0x76, 70)
        if frame is None or frame[2] != 2:
            raise RuntimeError(f'ID {motor} speed mode unconfirmed')


def measure(bus, writer, elapsed_origin, motor, wheel, trial, amplitude, accel):
    stages = (('initial_zero', 0., 2), ('positive', amplitude, 3), ('zero_after_positive', 0., 3),
              ('negative', -amplitude, 3), ('zero_after_negative', 0., 3))
    count = 0
    deadline = time.monotonic_ns()
    for stage, target, seconds in stages:
        raw = round(target / RAD_PER_RPM * 10)
        end = deadline + seconds * 1_000_000_000
        while deadline < end:
            time.sleep(max(0, deadline - time.monotonic_ns()) / 1e9)
            if time.monotonic_ns() >= end:
                deadline = end
                break
            tx, rx, frame = bus.drive(motor, raw, accel)
            if frame is None:
                raise RuntimeError(f'ID {motor} feedback absent for 55 ms in {stage}')
            speed_raw, current_raw = struct.unpack('>hh', frame[2:6])
            speed = speed_raw / 10 * RAD_PER_RPM
            relative_tx = (tx - elapsed_origin) / 1e9
            relative_rx = (rx - elapsed_origin) / 1e9
            writer.writerow((relative_rx, wheel, raw / 10 * RAD_PER_RPM, speed,
                             relative_tx, relative_rx, target, (rx - tx) / 1e6,
                             trial, amplitude, stage, motor, raw, speed_raw, current_raw,
                             frame[7], frame[8], accel))
            count += 1
            if frame[8] or abs(speed_raw) > 600 or abs(current_raw) * 4 / 32767 > .65 or frame[7] >= 60:
                raise RuntimeError(f'ID {motor} crossed bench stop limit in {stage}: {list(frame)}')
            now = time.monotonic_ns()
            deadline += ((now - deadline) // PERIOD_NS + 1) * PERIOD_NS
        deadline = max(deadline, end)
    return count


def collect(args, output):
    owners = subprocess.run(['fuser', args.port], capture_output=True, text=True, timeout=3)
    if owners.returncode != 1 or owners.stdout.strip() or owners.stderr.strip():
        raise RuntimeError('motor UART unavailable or in use')
    fd = os.open(args.port, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
    active, configured = None, False
    bus = MotorBus(fd)
    writer = csv.writer(output)
    writer.writerow(FIELDS)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[2] = (attrs[2] | termios.CLOCAL | termios.CREAD) & ~termios.CRTSCTS
        attrs[4:6] = [termios.B38400, termios.B38400]
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        configured = True
        origin = time.monotonic_ns()
        for motor, _ in WHEELS:
            bus.disable(motor)
        for motor, wheel in WHEELS:
            active = motor
            bus.arm_speed(motor)
            for amplitude in (.5, 1., 2., 4.):
                for trial in range(1, args.repeats + 1):
                    count = measure(bus, writer, origin, motor, wheel, trial, amplitude, args.accel)
                    output.flush()
                    print(f'{wheel}: ±{amplitude:g} rad/s trial {trial}/{args.repeats}, {count} valid replies', flush=True)
            bus.disable(motor)
            active = None
    finally:
        errors = []
        if configured:
            operations = [(f'zero ID {active}', lambda: bus.drive(active, 0, args.accel))] if active else []
            operations.extend((f'disable ID {motor}', lambda motor=motor: bus.disable(motor)) for motor, _ in WHEELS)
            for label, action in operations:
                try:
                    action()
                    print(label, flush=True)
                except Exception as error:
                    errors.append(f'{label}: {error}')
        os.close(fd)
        if errors:
            raise RuntimeError('shutdown command failed: ' + ', '.join(errors))


def integer_in_range(minimum, maximum):
    def parse(text):
        value = int(text)
        if not minimum <= value <= maximum:
            raise argparse.ArgumentTypeError(f'expected {minimum}..{maximum}')
        return value
    return parse


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyS8')
    parser.add_argument('--output', required=True, help='new CSV path')
    parser.add_argument('--accel', type=integer_in_range(0, 255), default=0)
    parser.add_argument('--repeats', type=integer_in_range(3, 5), default=3)
    args = parser.parse_args()

    def interrupt(signum, _):
        raise InterruptedError(f'signal {signum}')

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupt)
    with open(args.output, 'x', newline='') as output:
        collect(args, output)


if __name__ == '__main__':
    main()
