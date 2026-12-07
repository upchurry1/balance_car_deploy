#pragma once

#include "core.hpp"
#include "wire.hpp"

#include <algorithm>
#include <cerrno>
#include <optional>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

namespace balance {

Stamp monotonic_now();
void sleep_until(Stamp target);

class Serial {
public:
    Serial(const std::string& path, int baud);
    ~Serial();
    Serial(const Serial&) = delete;
    Serial& operator=(const Serial&) = delete;
    void send(const wire::MotorFrame& frame);
    bool wait_readable_until(Stamp deadline) const;

    template <typename Handle>
    void receive(Handle handle)
    {
        std::uint8_t bytes[256];
        for (int read_count = 0; read_count < 4; ++read_count) {
            const auto n = read(fd_, bytes, sizeof(bytes));
            if (n == 0 || (n < 0 && (errno == EAGAIN || errno == EINTR))) return;
            if (n < 0) throw std::system_error(errno, std::generic_category(), "serial read");
            const auto stamp = monotonic_now();
            for (ssize_t i = 0; i < n; ++i) handle(bytes[i], stamp);
        }
        throw std::runtime_error("UART receive backlog exceeded");
    }
private:
    bool wait_until(short events, Stamp deadline) const;
    int fd_;
};

template <std::size_t N>
class FrameParser {
public:
    template <typename Accept>
    void push(std::uint8_t byte, Accept accept)
    {
        bytes_[used_++] = byte;
        if (used_ != N) return;
        if (accept(bytes_)) {
            used_ = 0;
        } else {
            std::move(bytes_.begin() + 1, bytes_.end(), bytes_.begin());
            --used_;
        }
    }
private:
    std::array<std::uint8_t, N> bytes_{};
    std::size_t used_{};
};

bool decode_imu(const std::array<std::uint8_t, 11>&, Stamp, ImuSample&);
bool decode_motor(const wire::MotorFrame&, Stamp, const std::array<WheelConfig, 2>&, MotorSample&);

class ImuUart {
public:
    explicit ImuUart(const ImuConfig& cfg) : serial_(cfg.port, cfg.baud) {}
    const ImuSample& sample();
private:
    Serial serial_;
    FrameParser<11> parser_;
    ImuSample latest_{};
};

// Implement this interface for a different motor protocol. It owns the only motor bus writer.
class MotorIo {
public:
    virtual ~MotorIo() = default;
    virtual MotorSample sample() = 0;
    virtual void enable_watchdog(std::size_t wheel) = 0;
    virtual void select_current(std::size_t wheel) = 0;
    virtual void select_velocity(std::size_t wheel) = 0;
    virtual void confirm_velocity(std::size_t wheel) = 0;
    virtual void enable(std::size_t wheel) = 0;
    virtual void send_zero(std::size_t wheel) = 0;
    virtual void send_target(std::size_t wheel, float target) = 0;
    virtual void disable(std::size_t wheel) = 0;
};

constexpr int motor_current_ready_phase = 6;
constexpr int motor_arm_complete_phase(ActionMode mode) { return mode == ActionMode::velocity ? 14 : 10; }
void motor_arm_step(MotorIo& motors, int phase);
bool stop_motors(MotorIo& motors, bool send_zero, Stamp pause);

class MotorUart final : public MotorIo {
public:
    explicit MotorUart(const HardwareConfig& cfg) : serial_(cfg.motor.port, cfg.motor.baud), wheels_(cfg.wheels),
                                                   motor_(cfg.motor) {}
    MotorSample sample() override;
    void wait_for_feedback_or_deadline(Stamp deadline) const;
    void enable_watchdog(std::size_t wheel) override;
    void select_current(std::size_t wheel) override;
    void select_velocity(std::size_t wheel) override;
    void confirm_velocity(std::size_t wheel) override;
    void enable(std::size_t wheel) override;
    void send_zero(std::size_t wheel) override;
    void send_target(std::size_t wheel, float target) override;
    void disable(std::size_t wheel) override;
private:
    void mode(std::size_t wheel, std::uint8_t code);
    void drive(std::size_t wheel, std::int16_t raw);
    Serial serial_;
    std::array<WheelConfig, 2> wheels_;
    MotorBusConfig motor_;
    FrameParser<10> parser_;
    MotorSample latest_{};
    std::array<std::optional<std::uint8_t>, 2> mode_ack_;
    std::array<std::optional<std::uint8_t>, 2> reported_mode_;
};

}  // namespace balance
