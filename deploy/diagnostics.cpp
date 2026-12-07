#include "diagnostics.hpp"
#include "uart.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>

namespace balance {

int probe_imu(const ImuConfig& cfg, int samples)
{
    ImuUart imu(cfg);
    auto deadline = monotonic_now() + 3'000 * ms;
    Stamp last_attitude = 0, last_gyro = 0, max_skew = 0;
    int count = 0;
    if (!cfg.imu_from_body) std::cout << "mounting quaternion unset, reporting IMU coordinates\n";
    std::cout << std::fixed << std::setprecision(4);
    while (count < samples && monotonic_now() < deadline) {
        const auto state = imu.sample();
        if (state.attitude_stamp > last_attitude && state.gyro_stamp > last_gyro) {
            const auto skew = std::abs(state.attitude_stamp - state.gyro_stamp);
            max_skew = std::max(max_skew, skew);
            last_attitude = state.attitude_stamp;
            last_gyro = state.gyro_stamp;
            const auto& q = state.world_from_imu;
            const auto& w = state.imu_gyro_deg_s;
            std::cout << "imu_to_world_wxyz=[" << q[0] << ',' << q[1] << ',' << q[2] << ',' << q[3]
                      << "] gyro_imu_deg_s=[" << w[0] << ',' << w[1] << ',' << w[2]
                      << "] skew_ms=" << skew / double(ms);
            if (cfg.imu_from_body) {
                const auto body = to_body(state, {}, *cfg.imu_from_body, {});
                std::cout << " gravity_body=[" << body.gravity[0] << ',' << body.gravity[1] << ',' << body.gravity[2]
                          << "] gyro_body_rad_s=[" << body.gyro_rad_s[0] << ',' << body.gyro_rad_s[1] << ','
                          << body.gyro_rad_s[2] << "] tilt_deg=" << tilt_degrees(body.gravity);
            }
            std::cout << '\n';
            ++count;
            deadline = monotonic_now() + 3'000 * ms;
        }
        if (count < samples) sleep_until(monotonic_now() + 2 * ms);
    }
    std::cout << "IMU pairs=" << count << " max_skew_ms=" << max_skew / double(ms) << '\n';
    if (count == samples) return 0;
    std::cerr << "IMU timeout waiting for both 0x52 (gyro) and 0x53 (attitude)\n";
    return 1;
}

int probe_motor(const MotorBusConfig& cfg, const std::vector<int>& ids)
{
    Serial serial(cfg.port, cfg.baud);
    bool all_healthy = true;
    for (const int id : ids) {
        bool received = false;
        for (int attempt = 0; attempt < 2 && !received; ++attempt) {
            FrameParser<10> parser;
            serial.send(wire::motor_frame(id, 0x74, 0));
            const auto deadline = monotonic_now() + 150 * ms;
            while (!received && monotonic_now() < deadline) {
                serial.receive([&](auto byte, Stamp) {
                    parser.push(byte, [&](const wire::MotorFrame& frame) {
                        if (frame[0] != id || frame[1] != 0x75 || wire::crc8_maxim(frame.data(), 9) != frame[9])
                            return false;
                        const int position = (int(frame[6]) << 8) | frame[7];
                        std::cout << "id=" << id << " reply=0x75 position_raw=" << position
                                  << " fault=0x" << std::hex << int(frame[8]) << std::dec << '\n';
                        received = true;
                        all_healthy = all_healthy && frame[8] == 0;
                        return true;
                    });
                });
                if (!received) sleep_until(monotonic_now() + 2 * ms);
            }
        }
        if (!received) {
            std::cerr << "id=" << id << " no valid 0x75 response to 0x74 query\n";
            all_healthy = false;
        }
    }
    return all_healthy ? 0 : 1;
}

int bench_zero_motors(const Config& cfg, const volatile std::sig_atomic_t& interrupted)
{
    MotorUart motors(cfg.hardware);
    const auto slot = cfg.motor_period / 2;
    if (!stop_motors(motors, false, slot)) throw std::runtime_error("initial motor disable failed");

    int phase = 0;
    std::array<Stamp, 2> last_stamp{};
    std::array<int, 2> samples{};
    Vec2 max_rpm{}, max_current{};
    Stamp enabled_at = 0;
    auto watch = [&](Stamp end) {
        while (monotonic_now() < end) {
            if (interrupted) throw std::runtime_error("zero-current bench interrupted");
            const auto state = motors.sample();
            for (std::size_t i = 0; i < last_stamp.size(); ++i) {
                if (last_stamp[i] >= state.stamp[i]) continue;
                last_stamp[i] = state.stamp[i];
                if (enabled_at && state.stamp[i] > enabled_at) ++samples[i];
                const float amps = std::abs(state.current_raw[i] * (4.f / 32767));
                max_rpm[i] = std::max(max_rpm[i], std::abs(state.rpm[i]));
                max_current[i] = std::max(max_current[i], amps);
                if (state.fault[i] || max_rpm[i] > 1.f || max_current[i] > .05f) {
                    std::cerr << "id=" << cfg.hardware.wheels[i].id << " rpm=" << state.rpm[i]
                              << " |current|_A=" << amps << " fault=" << int(state.fault[i]) << '\n';
                    throw std::runtime_error("unexpected motion, current or fault during zero-current bench");
                }
            }
            sleep_until(std::min(end, monotonic_now() + 2 * ms));
        }
    };

    try {
        for (; phase < motor_arm_complete_phase(cfg.policy.mode);) {
            if (interrupted) throw std::runtime_error("zero-current bench interrupted");
            const auto send_at = monotonic_now();
            motor_arm_step(motors, phase);
            ++phase;
            if (phase >= motor_current_ready_phase) watch(send_at + slot);
            else sleep_until(send_at + slot);
        }
        enabled_at = monotonic_now();
        for (int i = 0; i < 20; ++i) {
            if (interrupted) throw std::runtime_error("zero-current bench interrupted");
            const auto send_at = monotonic_now();
            motors.send_zero(static_cast<std::size_t>(i % 2));
            watch(send_at + slot);
        }
        if (samples[0] < 3 || samples[1] < 3) throw std::runtime_error("missing fresh dual-motor feedback");
    } catch (...) {
        stop_motors(motors, phase >= motor_current_ready_phase, slot);
        throw;
    }
    if (!stop_motors(motors, true, slot)) throw std::runtime_error("final motor disable failed");
    for (std::size_t i = 0; i < samples.size(); ++i) {
        std::cout << "id=" << cfg.hardware.wheels[i].id << " feedback_samples=" << samples[i]
                  << " max_abs_rpm=" << max_rpm[i] << " max_abs_current_A=" << max_current[i] << '\n';
    }
    std::cout << "zero-current sequence passed; both motors acknowledged disable\n";
    return 0;
}

}  // namespace balance
