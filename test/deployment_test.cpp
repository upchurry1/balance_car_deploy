#include "core.hpp"
#include "uart.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace balance;

namespace {

void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

void near(float got, float expected)
{
    if (!(std::abs(got - expected) < 1e-5f))
        throw std::runtime_error("expected " + std::to_string(expected) + ", got " + std::to_string(got));
}

void observations(const PolicyConfig& cfg)
{
    const Quat identity{1, 0, 0, 0};
    check(gravity_body(identity, identity) == Vec3{0, 0, -1}, "upright gravity");
    const auto pitch = quaternion_from_rpy(0, 30, 80);
    const auto g = gravity_body(pitch, identity);
    near(g[0], 0.5f);
    near(g[1], 0);
    near(g[2], -std::sqrt(0.75f));
    near(tilt_degrees(g), 30);

    const auto mount = quaternion_from_rpy(0, 0, 90);
    ImuSample imu{quaternion_from_rpy(0, 0, -90), {0, 180, 0}, 10 * ms, 11 * ms};
    MotorSample motor{{60, 60}, {12 * ms, 15 * ms}, {}};
    std::array<WheelConfig, 2> wheels{};
    wheels[0].encoder_sign = -1;
    wheels[1].encoder_sign = 1;
    const auto state = to_body(imu, motor, mount, wheels);
    constexpr float pi = 3.14159265358979323846f;
    near(state.gravity[2], -1);
    near(state.gyro_rad_s[0], pi);
    near(state.gyro_rad_s[1], 0);
    near(state.wheel_rad_s[0], -2 * pi);
    near(state.wheel_rad_s[1], 2 * pi);
    check(synchronized(imu, motor, 20 * ms, 10 * ms, 5 * ms), "fresh synchronized sensors");
    check(!synchronized(imu, motor, 20 * ms, 10 * ms, 4 * ms), "sensor skew");
    check(!synchronized(imu, motor, 20 * ms, 9 * ms, 5 * ms), "stale sensor");
    check(!synchronized(imu, motor, 14 * ms, 10 * ms, 5 * ms), "future sensor stamp");
    auto staggered_imu = imu;
    staggered_imu.attitude_stamp = 37 * ms;
    staggered_imu.gyro_stamp = 38 * ms;
    check(!synchronized(staggered_imu, motor, 40 * ms, 60 * ms, 25 * ms), "old skew limit rejects staggered feedback");
    check(synchronized(staggered_imu, motor, 40 * ms, 60 * ms, 35 * ms), "normal staggered wheel feedback");
    check(!synchronized(staggered_imu, motor, 80 * ms, 60 * ms, 35 * ms), "staggered wheel feedback still expires");
    staggered_imu.gyro_stamp = 48 * ms;
    check(!synchronized(staggered_imu, motor, 50 * ms, 60 * ms, 35 * ms), "excessive sensor skew still fails");

    ObservationBuilder builder(cfg);
    auto first = builder.push(state, {0, 0.3f, 1.2f}, {});
    for (std::size_t i = 0; i < 4; ++i) {
        near(first[3*i + 2], -1);
        near(first[12 + 3*i], .2f * pi);
        near(first[24 + 2*i], -.2f * pi);
        near(first[32 + 3*i + 1], .3f);
        near(first[44 + 2*i], 0);
    }

    // Independent fixture: terms have distinct values for every frame and channel.
    for (int i = 1; i <= 5; ++i) {
        const float n = static_cast<float>(i);
        builder.push({{n, n+1, n+2}, {n+10, n+11, n+12}, {n+20, n+21}}, {0, n+30, n+31}, {n+40, -n});
    }
    const auto& actual = builder.push({{6, 7, 8}, {16, 17, 18}, {26, 27}}, {0, 36, 37}, {46, -6});
    const Observation expected{
        3,4,5, 4,5,6, 5,6,7, 6,7,8,
        2.6f,2.8f,3, 2.8f,3,3.2f, 3,3.2f,3.4f, 3.2f,3.4f,3.6f,
        2.3f,2.4f, 2.4f,2.5f, 2.5f,2.6f, 2.6f,2.7f,
        0,33,34, 0,34,35, 0,35,36, 0,36,37,
        43,-3, 44,-4, 45,-5, 46,-6};
    for (std::size_t i = 0; i < actual.size(); ++i) near(actual[i], expected[i]);
    builder.reset();
    check(builder.push(state, {0, 0.3f, 1.2f}, {}) == first, "reset fills each term with first sample");
}

void actions(const PolicyConfig& cfg)
{
    auto effort_cfg = cfg;
    effort_cfg.mode = ActionMode::effort;
    effort_cfg.action_scale = {.15f, .15f};
    const auto effort = process_action({.5f, -3}, effort_cfg);
    near(effort.target[0], .075f);
    near(effort.target[1], -.15f);
    near(effort.previous[1], -3.f);
    near(process_action({9, 0}, effort_cfg).target[0], .15f);
    bool rejected = false;
    try { process_action({std::numeric_limits<float>::infinity(), 0}, effort_cfg); }
    catch (const std::runtime_error&) { rejected = true; }
    check(rejected, "nonfinite action must be rejected");

    WheelConfig w{1, 1, -1, .1f, 4, 1};
    check(current_command(.15f, w) == -8191, "current limit and sign");
    check(current_command(-.05f, w) == 4095, "direct-drive torque constant and calibrated current scale");

    auto velocity_cfg = cfg;
    velocity_cfg.mode = ActionMode::velocity;
    velocity_cfg.action_scale = {29.f, 29.f};
    const auto velocity = process_action({1.5f, -.5f}, velocity_cfg);
    check(velocity.previous == Vec2{1, -.5f} && velocity.target == Vec2{29, -14.5f}, "velocity action units and clipping");
    check(velocity_command(29, w) == 2769 && velocity_command(-14.5f, w) == -1385, "velocity UART units and sign");
    w.encoder_sign = -1;
    check(velocity_command(29, w) == -2769, "velocity command follows encoder direction");
    ObservationBuilder history(velocity_cfg);
    const BodySample body{{0, 0, -1}, {}, {}};
    history.push(body, {}, {});
    const auto& input = history.push(body, {}, velocity.previous);
    check(input[48] == 0 && input[49] == 0 && input[50] == 1 && input[51] == -.5f,
          "last_action stores clipped action in the newest history frame");
}

void sensor_late_reply()
{
    constexpr Stamp now = 100 * ms;
    ImuSample imu{};
    imu.attitude_stamp = imu.gyro_stamp = now - 3140 * 1000;
    MotorSample motor{};
    motor.stamp = {now - 6960 * 1000, now - 38930 * 1000};

    SensorTickGate gate;
    const auto check_tick = [&] { return gate.check(imu, motor, now, 60 * ms, 35 * ms); };
    check(check_tick() == SensorTick::hold, "single fresh but late wheel reply holds one tick");
    check(check_tick() == SensorTick::fault, "consecutive misalignment faults before data expires");

    gate.reset();
    check(check_tick() == SensorTick::hold, "reset permits one hold");
    motor.stamp[1] = now - 10 * ms;
    check(check_tick() == SensorTick::proceed, "fresh wheel reply resumes inference");
    motor.stamp[1] = now - 38930 * 1000;
    check(check_tick() == SensorTick::hold, "healthy snapshot restores hold budget");

    gate.reset();
    imu.attitude_stamp = now - 45 * ms;
    check(check_tick() == SensorTick::fault, "IMU pair skew faults immediately");
    imu.attitude_stamp = imu.gyro_stamp;
    motor.stamp[1] = now - 61 * ms;
    check(check_tick() == SensorTick::fault, "expired wheel reply faults immediately");
    motor.stamp[1] = 0;
    check(check_tick() == SensorTick::fault, "missing wheel reply faults immediately");
}

void protocol()
{
    auto cmd = wire::motor_frame(1, 0xa0, 0x0800);
    check(cmd == wire::MotorFrame{1, 0xa0, 8, 0, 0, 0, 0, 0, 0, 0x6f}, "motor command CRC");
    std::array<WheelConfig, 2> wheels{};
    wheels[0].id = 5;
    wheels[1].id = 1;
    auto fb = wire::motor_frame(1, 0x65, static_cast<std::uint16_t>(-125));
    MotorSample motor;
    FrameParser<10> motor_parser;
    auto decode = [&](const auto& frame) { return decode_motor(frame, 3, wheels, motor); };
    motor_parser.push(0xff, decode);
    auto corrupt = fb;
    corrupt[9] ^= 1;
    for (auto byte : corrupt) motor_parser.push(byte, decode);
    check(motor.stamp[1] == 0, "invalid motor CRC");
    for (auto byte : fb) motor_parser.push(byte, decode);
    check(motor.stamp[0] == 0 && motor.stamp[1] == 3, "motor ID mapping and resync");
    near(motor.rpm[1], -12.5f);

    ImuSample imu;
    std::array<std::uint8_t, 11> attitude{0x55, 0x53, 0, 0, 0, 0x40, 0, 0, 0, 0, 0xe8};
    check(decode_imu(attitude, 8, imu), "JY901P attitude frame");
    check(imu.attitude_stamp == 8 && imu.gyro_stamp == 0, "independent sensor timestamps");
    near(gravity_body(imu.world_from_imu, {1,0,0,0})[0], 1);
}

}  // namespace

int main(int argc, char** argv)
{
    try {
        check(argc == 2, "expected path to model deploy.yaml");
        const auto cfg = load_policy(argv[1]);
        observations(cfg);
        actions(cfg);
        sensor_late_reply();
        protocol();
        std::cout << "deployment core verified\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
