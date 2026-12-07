"""Exercise the hardware entry point using two Linux pseudo terminals."""

import errno
import json
import os
import pty
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path


# ONNX Identity graph returning a fixed [1.5, -2] for a declared [1,52] float input.
FIXTURE_MODEL = bytes.fromhex(
    '08083a7d0a1e0a0973796e7468657469631207616374696f6e7322084964656e74697479'
    '120c636f6e74726f6c5f746573742a1b080108021001420973796e7468657469634a08'
    '0000c03f000000c05a150a036f6273120e0a0c080112080a0208010a02083462190a07'
    '616374696f6e73120e0a0c080112080a0208010a0208024202100d'
)


def fixture_policy(policy_dir, velocity):
    observations = (policy_dir / 'deploy.yaml').read_text().split('\nobservations:', 1)[1]
    action = 'JointVelocityAction' if velocity else 'JointEffortAction'
    config = dict(joint_ids_map=[0, 1], step_dt=.02, stiffness=[0, 0], damping=[0, 0],
                  actions={action: dict(joint_ids=[0, 1], joint_names=['left_joint', 'right_joint'],
                                        offset=[0, 0], scale=[29, 29] if velocity else [.15, .15],
                                        clip=[[-29, 29], [-29, 29]] if velocity else None)})
    header = '\n'.join(f'{key}: {json.dumps(value)}' for key, value in config.items())
    return header + '\nobservations:' + observations


def crc8(payload):
    result = 0
    for byte in payload:
        result ^= byte
        for _ in range(8):
            result = (result >> 1) ^ (0x8C if result & 1 else 0)
    return result


def imu_frame(kind, first_axis_raw=0):
    payload = bytes((0x55, kind)) + struct.pack('<h', first_axis_raw) + bytes(6)
    return payload + bytes((sum(payload) % 256,))


class Bus:
    def __init__(self):
        self.imu, self.imu_slave = pty.openpty()
        self.motor, self.motor_slave = pty.openpty()
        os.set_blocking(self.imu, False)
        os.set_blocking(self.motor, False)
        self.pending = bytearray()
        self.frames = []
        self.drop_mode_ack = None
        self.wrong_velocity_readback = False
        self.imu_roll_raw = 0
        self.speed_raw = (60, -30)
        self.motor_mode = [2, 2]

    def close(self):
        for fd in (self.imu, self.imu_slave, self.motor, self.motor_slave):
            os.close(fd)

    def step(self, send_imu):
        if send_imu:
            try:
                os.write(self.imu, imu_frame(0x52) + imu_frame(0x53, self.imu_roll_raw))
            except BlockingIOError:
                pass
        try:
            self.pending.extend(os.read(self.motor, 256))
        except OSError as error:
            if error.errno not in (errno.EAGAIN, errno.EIO):
                raise
        while len(self.pending) >= 10:
            frame = bytes(self.pending[:10])
            if frame[0] not in (1, 2) or frame[1] not in (0x64, 0x74, 0x75, 0xA0) or crc8(frame[:9]) != frame[9]:
                del self.pending[0]
                continue
            del self.pending[:10]
            self.frames.append(frame)
            if frame[1] == 0x64:
                feedback = (bytes((frame[0], 0x65)) + struct.pack('>h', self.speed_raw[frame[0] - 1])
                            + bytes((0, 0, 0, 24, 0)))
                os.write(self.motor, feedback + bytes((crc8(feedback),)))
            elif frame[1] == 0x74:
                feedback = bytes((frame[0], 0x75, 0, 0, 0, 0, 0x20, 0, 0))
                os.write(self.motor, feedback + bytes((crc8(feedback),)))
            elif frame[1] == 0x75:
                mode = 1 if self.wrong_velocity_readback else self.motor_mode[frame[0] - 1]
                feedback = bytes((frame[0], 0x76, mode)) + bytes(6)
                os.write(self.motor, feedback + bytes((crc8(feedback),)))
            elif (frame[0], frame[2]) != self.drop_mode_ack:
                if frame[2] <= 3:
                    self.motor_mode[frame[0] - 1] = frame[2]
                elif frame[2] == 8:
                    self.motor_mode[frame[0] - 1] = 1
                feedback = bytes((frame[0], 0xA1, self.motor_mode[frame[0] - 1])) + bytes(6)
                os.write(self.motor, feedback + bytes((crc8(feedback),)))


def exercise_probes(exe):
    bus = Bus()
    hardware = dict(imu_port=os.ttyname(bus.imu_slave), imu_baud=230400,
                    imu_attitude='jy901p_rpy_zyx_imu_to_world', imu_from_body_wxyz=[1, 0, 0, 0],
                    motor_port=os.ttyname(bus.motor_slave), motor_baud=38400,
                    motor_protocol='motor_uart_current_v1')
    try:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'probes.json'
            path.write_text(json.dumps(dict(hardware=hardware)))
            for args, expected in [(['--probe-imu', '--steps', '3'], 'IMU pairs=3'),
                                   (['--probe-motor', '1', '--probe-motor', '2'], 'id=2 reply=0x75')]:
                with subprocess.Popen([exe, '--config', str(path), *args], stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, text=True) as probe:
                    end = time.monotonic() + 2
                    while probe.poll() is None and time.monotonic() < end:
                        bus.step('--probe-imu' in args)
                        time.sleep(0.005)
                    if probe.poll() is None:
                        probe.terminate()
                    output, _ = probe.communicate(timeout=2)
                    assert probe.returncode == 0 and expected in output, output
            assert [(frame[0], frame[1]) for frame in bus.frames] == [(1, 0x74), (2, 0x74)], bus.frames
    finally:
        bus.close()


def exercise(exe, policy_dir, fault):
    bus = Bus()
    velocity = fault in ('velocity_run', 'velocity_readback')
    bounded = fault in ('bounded_run', 'velocity_run')
    missing_ack = fault == 'mode_ack'
    zero_bench = fault in ('zero_bench', 'zero_motion')
    if fault == 'zero_bench':
        bus.speed_raw = (0, 0)
    if missing_ack:
        bus.drop_mode_ack = (2, 0x10)
    bus.wrong_velocity_readback = fault == 'velocity_readback'
    wheel = dict(encoder_sign=1)
    if not velocity:
        wheel.update(torque_sign=1, joint_kt_nm_per_amp=0.30, amps_at_full_scale=4, max_current_a=0.10)
    config = dict(model=str(policy_dir / 'policy.onnx'), policy_config=str(policy_dir / 'deploy.yaml'),
                  control_socket=f'balance-car-test-{fault}-{os.getpid()}',
                  timing=dict(sensor_age_ms=60, sensor_skew_ms=35, action_timeout_ms=60, imu_period_ms=5, motor_control_period_ms=4,
                              motor_period_ms=20, arm_timeout_ms=1500),
                  safety=dict(arm_tilt_deg=10, stop_tilt_deg=30),
                  commands=dict(vx=[0, 0], vy=[0, 0], wz=[0, 0], initial=[0, 0, 0]),
                  hardware=dict(confirmed=not zero_bench, imu_port=os.ttyname(bus.imu_slave), imu_baud=230400,
                                imu_attitude='jy901p_rpy_zyx_imu_to_world', imu_from_body_wxyz=[1, 0, 0, 0],
                                motor_port=os.ttyname(bus.motor_slave), motor_baud=38400,
                                motor_protocol='motor_uart_speed_v1' if velocity else 'motor_uart_current_v1',
                                zero_enable_sequence_verified=not zero_bench,
                                left_joint=dict(wheel, id=1), right_joint=dict(wheel, id=2)))
    try:
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            path = directory / 'fixture.json'
            model = directory / 'fixture.onnx'
            policy_yaml = directory / 'policy.yaml'
            model.write_bytes(FIXTURE_MODEL)
            policy_yaml.write_text(fixture_policy(policy_dir, velocity))
            config.update(model=str(model), policy_config=str(policy_yaml))
            cmd = [exe, '--config', str(path)]
            if fault == 'bounded_run':
                for field, message in [('confirmed', 'hardware disabled: confirm'),
                                       ('zero_enable_sequence_verified', 'verify current-mode/zero/enable')]:
                    config['hardware'][field] = False
                    path.write_text(json.dumps(config))
                    rejected = subprocess.run(cmd + ['--hardware'], capture_output=True, text=True, timeout=2)
                    assert rejected.returncode != 0 and message in rejected.stderr, rejected
                    config['hardware'][field] = True
                config['timing']['motor_period_ms'] = 4
                path.write_text(json.dumps(config))
                rejected = subprocess.run(cmd + ['--hardware'], capture_output=True, text=True, timeout=2)
                assert rejected.returncode != 0 and 'UART bandwidth insufficient' in rejected.stderr, rejected
                config['timing']['motor_period_ms'] = 20
            if fault == 'velocity_run':
                config['hardware']['motor_protocol'] = 'motor_uart_current_v1'
                path.write_text(json.dumps(config))
                rejected = subprocess.run(cmd + ['--hardware'], capture_output=True, text=True, timeout=2)
                assert rejected.returncode != 0 and 'policy action type does not match' in rejected.stderr, rejected
                config['hardware']['motor_protocol'] = 'motor_uart_speed_v1'
            path.write_text(json.dumps(config))  # JSON is a YAML 1.2 subset.
            mode = '--bench-zero-motors' if zero_bench else '--hardware'
            with subprocess.Popen(cmd + [mode], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True) as controller:
                def spin(predicate, timeout=1.5, send_imu=True):
                    end = time.monotonic() + timeout
                    while time.monotonic() < end:
                        bus.step(send_imu)
                        if predicate():
                            return
                        if controller.poll() is not None:
                            raise RuntimeError('controller exited early: ' + controller.stdout.read())
                        time.sleep(0.004)
                    raise RuntimeError(f'{fault}: simulated UART timed out, last frames {bus.frames[-8:]}')

                def ctl(value, send_imu=True):
                    with subprocess.Popen(cmd + ['ctl', *value.split()], stdout=subprocess.PIPE,
                                          stderr=subprocess.STDOUT, text=True) as client:
                        spin(lambda: client.poll() is not None, send_imu=send_imu)
                        return client.returncode, client.stdout.read().strip()

                try:
                    if zero_bench:
                        spin(lambda: controller.poll() is not None, send_imu=False)
                        output = controller.stdout.read()
                        expected = 'zero-current sequence passed' if fault == 'zero_bench' else 'unexpected motion'
                        assert expected in output and controller.returncode == (0 if fault == 'zero_bench' else 1), output
                        assert all(f[2:4] == b'\0\0' for f in bus.frames if f[1] == 0x64), bus.frames
                        assert [f[:3] for f in bus.frames[-2:]] == [b'\x01\xa0\x09', b'\x02\xa0\x09'], bus.frames
                        return
                    spin(lambda: len(bus.frames) >= 2)
                    assert all(frame[1:3] == b'\xa0\x09' for frame in bus.frames)
                    for _ in range(8):
                        bus.step(True)
                        time.sleep(0.005)
                    if bounded:
                        assert ctl('arm-for 99')[0] == 1
                        assert ctl('arm-for 120001')[0] == 1
                    arm_command = 'arm-for 400' if bounded or missing_ack else 'arm'
                    if fault == 'stale_imu':
                        arm_command = 'arm-for 120000'
                    assert ctl(arm_command)[0] == 0
                    if missing_ack:
                        spin(lambda: controller.poll() is not None)
                        assert controller.returncode == 1
                        assert 'no matching 0xA1 mode acknowledgment' in controller.stdout.read()
                        assert all(f[1] != 0x64 and f[1:3] != b'\xa0\x08' for f in bus.frames), bus.frames
                        return
                    if bus.wrong_velocity_readback:
                        spin(lambda: controller.poll() is not None)
                        assert controller.returncode == 1
                        assert 'velocity mode not confirmed' in controller.stdout.read()
                        assert all(f[2:4] == b'\0\0' for f in bus.frames if f[1] == 0x64), bus.frames
                        return
                    spin(lambda: {f[0] for f in bus.frames if f[1] == 0x64 and f[2:4] != b'\0\0'} == {1, 2})
                    if bounded:
                        code, output = ctl('telemetry')
                        assert code == 0 and output.startswith('running'), output
                        assert all(field in output for field in ('left_rpm=6.000', 'right_temp_c=24', 'gyro_age_ms=')), output
                    for wheel_id in (1, 2):
                        frames = [f[1:4] for f in bus.frames if f[0] == wheel_id]
                        assert frames[:6] == [b'\xa0\x09\x00', b'\xa0\x09\x00', b'\xa0\x10\x00',
                                              b'\xa0\x01\x00', b'\x64\x00\x00', b'\xa0\x08\x00'], frames
                        if velocity:
                            assert frames[6:9] == [b'\xa0\x02\x00', b'\x75\x00\x00', b'\x64\x00\x00'], frames
                    initial = len(bus.frames)
                    if fault == 'lease':
                        controller.send_signal(signal.SIGSTOP)
                    if fault == 'tilt':
                        bus.imu_roll_raw = 8192  # 45 degrees.
                    spin(lambda: {f[0] for f in bus.frames[initial:] if f[1:3] == b'\xa0\x09'} == {1, 2},
                         send_imu=fault != 'stale_imu')
                    assert {f[0] for f in bus.frames[initial:] if f[1:4] == b'\x64\x00\x00'} == {1, 2}
                    raw = [abs(int.from_bytes(f[2:4], 'big', signed=True)) for f in bus.frames if f[1] == 0x64]
                    if velocity:
                        for f in bus.frames:
                            if f[1] == 0x64:
                                command = int.from_bytes(f[2:4], 'big', signed=True)
                                assert command in (0, 2769 if f[0] == 1 else -2769), f
                    else:
                        assert max(raw) <= 819, raw
                    controller.send_signal(signal.SIGCONT)
                    code, output = ctl('status', send_imu=False)
                    assert code == 0 and output.startswith('disarmed' if bounded else 'fault'), output
                    if fault == 'stale_imu':
                        assert all(f'{term}_age_ms=' in output for term in ('attitude', 'gyro', 'left_rpm', 'right_rpm')), output
                        assert 'skew_limit_ms=35' in output, output
                    if fault == 'tilt':
                        reason = 'excessive tilt during policy control: tilt_deg=45.00 tilt_limit_deg=30.00'
                        assert reason in output, output
                        code, output = ctl('arm')
                        assert code == 1 and output == 'error fault latched: ' + reason, output
                    assert ctl('stop', send_imu=False)[0] == 0
                    assert controller.wait(timeout=3) == (0 if bounded else 1)
                finally:
                    if controller.poll() is None:
                        controller.send_signal(signal.SIGCONT)
                        controller.terminate()
                        controller.wait(timeout=3)
    finally:
        bus.close()


if __name__ == '__main__':
    exercise_probes(sys.argv[1])
    for scenario in ('bounded_run', 'velocity_run', 'velocity_readback', 'stale_imu', 'tilt', 'lease', 'mode_ack',
                     'zero_bench', 'zero_motion'):
        exercise(sys.argv[1], Path(sys.argv[2]), scenario)
    print('PTY simulation verified probes, bounded run, mode ACK and zero-current bench')
