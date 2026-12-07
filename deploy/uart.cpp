#include "uart.hpp"

#include <fcntl.h>
#include <iostream>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>

namespace balance {
namespace {

speed_t baud_flag(int baud)
{
    switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::runtime_error("unsupported UART baud rate");
    }
}

}  // namespace

Stamp monotonic_now()
{
    timespec t{};
    if (clock_gettime(CLOCK_MONOTONIC, &t) != 0)
        throw std::system_error(errno, std::generic_category(), "monotonic clock");
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}

void sleep_until(Stamp target)
{
    const timespec t{static_cast<time_t>(target / 1000000000LL), static_cast<long>(target % 1000000000LL)};
    const int error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr);
    if (error != 0 && error != EINTR) throw std::system_error(error, std::generic_category(), "sleep");
}

Serial::Serial(const std::string& path, int baud)
{
    const auto speed = baud_flag(baud);
    fd_ = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) throw std::system_error(errno, std::generic_category(), path);
    try {
        termios tty{};
        if (ioctl(fd_, TIOCEXCL) || tcgetattr(fd_, &tty))
            throw std::system_error(errno, std::generic_category(), "UART setup " + path);
        cfmakeraw(&tty);
        tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
        tty.c_cflag |= CLOCAL | CREAD | CS8;
        tty.c_cc[VMIN] = 1;
        tty.c_cc[VTIME] = 0;
        if (cfsetispeed(&tty, speed) || cfsetospeed(&tty, speed) ||
            tcsetattr(fd_, TCSANOW, &tty) || tcflush(fd_, TCIOFLUSH))
            throw std::system_error(errno, std::generic_category(), "UART configuration " + path);
    } catch (...) {
        close(fd_);
        throw;
    }
}

Serial::~Serial() { close(fd_); }

bool Serial::wait_until(short events, Stamp deadline) const
{
    const auto remaining = deadline - monotonic_now();
    if (remaining <= 0) return false;
    const timespec timeout{static_cast<time_t>(remaining / 1000000000LL),
                           static_cast<long>(remaining % 1000000000LL)};
    pollfd port{fd_, events, 0};
    const int result = ppoll(&port, 1, &timeout, nullptr);
    if (result < 0) {
        if (errno == EINTR) return false;
        throw std::system_error(errno, std::generic_category(), "UART poll");
    }
    if (port.revents & (POLLERR | POLLHUP | POLLNVAL)) throw std::runtime_error("UART poll reported a port failure");
    return (port.revents & events) != 0;
}

bool Serial::wait_readable_until(Stamp deadline) const { return wait_until(POLLIN, deadline); }

void Serial::send(const wire::MotorFrame& frame)
{
    const auto deadline = monotonic_now() + 4 * ms;
    std::size_t sent = 0;
    while (sent < frame.size() && monotonic_now() < deadline) {
        const auto n = write(fd_, frame.data() + sent, frame.size() - sent);
        if (n > 0) {
            sent += static_cast<std::size_t>(n);
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n < 0 && errno != EAGAIN) {
            throw std::system_error(errno, std::generic_category(), "serial write");
        } else if (!wait_until(POLLOUT, deadline)) break;
    }
    if (sent != frame.size()) {
        tcflush(fd_, TCOFLUSH);
        throw std::runtime_error("motor UART write timeout");
    }
}

bool decode_imu(const std::array<std::uint8_t, 11>& frame, Stamp stamp, ImuSample& state)
{
    if (frame[0] != 0x55 || !wire::jy901_checksum(frame.data())) return false;
    const Vec3 raw{static_cast<float>(wire::signed16(frame[3], frame[2])),
                   static_cast<float>(wire::signed16(frame[5], frame[4])),
                   static_cast<float>(wire::signed16(frame[7], frame[6]))};
    if (frame[1] == 0x52) {
        for (std::size_t i = 0; i < raw.size(); ++i) state.imu_gyro_deg_s[i] = raw[i] * (2000.f / 32768);
        state.gyro_stamp = stamp;
    } else if (frame[1] == 0x53) {
        constexpr float scale = 180.f / 32768;
        state.world_from_imu = quaternion_from_rpy(raw[0] * scale, raw[1] * scale, raw[2] * scale);
        state.attitude_stamp = stamp;
    }
    return true;
}

bool decode_motor(const wire::MotorFrame& frame, Stamp stamp, const std::array<WheelConfig, 2>& wheels,
                  MotorSample& state)
{
    if (frame[1] != 0x65 || wire::crc8_maxim(frame.data(), 9) != frame[9]) return false;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        if (frame[0] != wheels[i].id) continue;
        state.rpm[i] = wire::signed16(frame[2], frame[3]) / 10.f;
        state.current_raw[i] = wire::signed16(frame[4], frame[5]);
        state.temperature_c[i] = frame[7];
        state.fault[i] = frame[8];
        state.stamp[i] = stamp;
        return true;
    }
    return false;
}

const ImuSample& ImuUart::sample()
{
    serial_.receive([&](auto byte, auto stamp) {
        parser_.push(byte, [&](const auto& frame) { return decode_imu(frame, stamp, latest_); });
    });
    return latest_;
}

MotorSample MotorUart::sample()
{
    serial_.receive([&](auto byte, auto stamp) {
        parser_.push(byte, [&](const auto& frame) {
            if (frame[1] != 0xa1 && frame[1] != 0x76) return decode_motor(frame, stamp, wheels_, latest_);
            if (wire::crc8_maxim(frame.data(), 9) != frame[9]) return false;
            for (std::size_t wheel = 0; wheel < wheels_.size(); ++wheel) {
                if (frame[0] != wheels_[wheel].id) continue;
                auto& replies = frame[1] == 0xa1 ? mode_ack_ : reported_mode_;
                replies[wheel] = frame[2];
                return true;
            }
            return false;
        });
    });
    return latest_;
}

void MotorUart::wait_for_feedback_or_deadline(Stamp deadline) const { serial_.wait_readable_until(deadline); }

void MotorUart::mode(std::size_t wheel, std::uint8_t code)
{
    sample();
    mode_ack_[wheel].reset();
    serial_.send(wire::motor_frame(wheels_[wheel].id, 0xa0, static_cast<std::uint16_t>(code) << 8));
    const auto deadline = monotonic_now() + 35 * ms;
    while (monotonic_now() < deadline) {
        sample();
        if (mode_ack_[wheel]) {
            const auto reported = *mode_ack_[wheel];
            // Some firmware returns the current control loop for action commands.
            const bool reports_current_after_enable = code == 0x08 && reported == 0x01;
            const bool reports_loop_after_action = (code == 0x09 || code == 0x10) && reported <= 0x03;
            if (reported == code || reports_current_after_enable || reports_loop_after_action) return;
        }
        if (!serial_.wait_readable_until(deadline)) break;
    }
    throw std::runtime_error("no matching 0xA1 mode acknowledgment for motor " + std::to_string(wheels_[wheel].id) +
                             ", mode " + std::to_string(code));
}

void MotorUart::enable_watchdog(std::size_t wheel) { mode(wheel, 0x10); }
void MotorUart::select_current(std::size_t wheel) { mode(wheel, 0x01); }
void MotorUart::select_velocity(std::size_t wheel) { mode(wheel, 0x02); }
void MotorUart::enable(std::size_t wheel) { mode(wheel, 0x08); }
void MotorUart::disable(std::size_t wheel) { mode(wheel, 0x09); }

void MotorUart::confirm_velocity(std::size_t wheel)
{
    sample();
    reported_mode_[wheel].reset();
    serial_.send(wire::motor_frame(wheels_[wheel].id, 0x75, 0));
    const auto deadline = monotonic_now() + 35 * ms;
    while (monotonic_now() < deadline) {
        sample();
        if (reported_mode_[wheel] == 0x02) return;
        if (reported_mode_[wheel]) break;
        if (!serial_.wait_readable_until(deadline)) break;
    }
    throw std::runtime_error("velocity mode not confirmed for motor " + std::to_string(wheels_[wheel].id));
}

void MotorUart::drive(std::size_t wheel, std::int16_t raw)
{
    auto frame = wire::motor_frame(wheels_[wheel].id, 0x64, static_cast<std::uint16_t>(raw));
    if (motor_.speed_accel) {
        frame[6] = motor_.speed_accel;
        frame[9] = wire::crc8_maxim(frame.data(), 9);
    }
    serial_.send(frame);
}

void MotorUart::send_zero(std::size_t wheel) { drive(wheel, 0); }

void MotorUart::send_target(std::size_t wheel, float target)
{
    const auto& config = wheels_[wheel];
    drive(wheel, motor_.mode == ActionMode::velocity ? velocity_command(target, config) : current_command(target, config));
}

void motor_arm_step(MotorIo& motors, int phase)
{
    const auto wheel = static_cast<std::size_t>(phase % 2);
    if (phase < 2) motors.disable(wheel);
    else if (phase < 4) motors.enable_watchdog(wheel);
    else if (phase < motor_current_ready_phase) motors.select_current(wheel);
    else if (phase < 8) motors.send_zero(wheel);
    else if (phase < 10) motors.enable(wheel);
    // Enable may restore the current loop on this firmware. Switch only after enabling at zero.
    else if (phase < 12) motors.select_velocity(wheel);
    else motors.confirm_velocity(wheel);
}

bool stop_motors(MotorIo& motors, bool send_zero, Stamp pause)
{
    bool healthy = true;
    auto send = [&](auto op) {
        for (std::size_t wheel = 0; wheel < 2; ++wheel) {
            try { op(wheel); }
            catch (const std::exception& e) {
                healthy = false;
                std::cerr << "motor shutdown: " << e.what() << '\n';
            }
            sleep_until(monotonic_now() + pause);
        }
    };
    if (send_zero) send([&](auto wheel) { motors.send_zero(wheel); });
    send([&](auto wheel) { motors.disable(wheel); });
    return healthy;
}

}  // namespace balance
