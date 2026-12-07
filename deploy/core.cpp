#include "core.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace balance {
namespace {

constexpr float deg = 0.01745329251994329577f;

void require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

template <std::size_t N, typename T = float>
std::array<T, N> array(const YAML::Node& node)
{
    require(node.IsSequence() && node.size() == N, "wrong YAML sequence length");
    std::array<T, N> values;
    for (std::size_t i = 0; i < N; ++i) values[i] = node[i].as<T>();
    return values;
}

template <std::size_t N>
bool finite(const std::array<float, N>& a)
{
    return std::all_of(a.begin(), a.end(), [](float x) { return std::isfinite(x); });
}

Quat unit(Quat q)
{
    double norm2 = 0;
    for (float x : q) norm2 += static_cast<double>(x) * x;
    require(std::isfinite(norm2) && norm2 >= 0.81 && norm2 <= 1.21, "invalid orientation quaternion");
    for (auto& x : q) x /= std::sqrt(norm2);
    return q;
}

Quat product(const Quat& a, const Quat& b)
{
    const auto [w, x, y, z] = a;
    const auto [v, i, j, k] = b;
    return {w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j, w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v};
}

Vec3 inverse_rotate(const Quat& q, const Vec3& v)
{
    auto r = product(product({q[0], -q[1], -q[2], -q[3]}, {0, v[0], v[1], v[2]}), q);
    return {r[1], r[2], r[3]};
}

template <std::size_t N>
std::array<float, N> observation_scale(const YAML::Node& node, const std::array<float, N>& expected)
{
    require(node["clip"].IsNull() && node["history_length"].as<int>() == 4,
            "policy requires null observation clip and four history frames");
    auto scale = array<N>(node["scale"]);
    require(scale == expected, "policy observation scales differ from balance_car_velocity");
    return scale;
}

WheelConfig load_wheel(const YAML::Node& node, ActionMode mode)
{
    WheelConfig w{};
    w.id = node["id"].as<int>();
    w.encoder_sign = node["encoder_sign"].as<int>();
    require(w.id >= 1 && w.id <= 255 && (w.encoder_sign == -1 || w.encoder_sign == 1), "invalid wheel ID or encoder sign");
    if (mode == ActionMode::velocity) return w;
    w.torque_sign = node["torque_sign"].as<int>();
    w.joint_kt_nm_per_amp = node["joint_kt_nm_per_amp"].as<float>();
    w.amps_at_full_scale = node["amps_at_full_scale"].as<float>();
    w.max_current_a = node["max_current_a"].as<float>();
    require(w.torque_sign == -1 || w.torque_sign == 1, "invalid wheel torque sign");
    for (float x : {w.joint_kt_nm_per_amp, w.amps_at_full_scale, w.max_current_a}) {
        require(std::isfinite(x) && x > 0, "wheel calibration must be positive and finite");
    }
    require(w.max_current_a <= w.amps_at_full_scale, "invalid current limit");
    return w;
}

ImuConfig parse_imu_config(const YAML::Node& hw)
{
    require(hw["imu_attitude"].as<std::string>() == "jy901p_rpy_zyx_imu_to_world",
            "no adapter for the selected IMU attitude convention");
    ImuConfig cfg{hw["imu_port"].as<std::string>(), hw["imu_baud"].as<int>(), std::nullopt};
    auto mount = hw["imu_from_body_wxyz"];
    if (mount && !mount.IsNull()) cfg.imu_from_body = unit(array<4>(mount));
    return cfg;
}

MotorBusConfig parse_motor_bus_config(const YAML::Node& hw)
{
    const auto protocol = hw["motor_protocol"].as<std::string>();
    require(protocol == "motor_uart_current_v1" || protocol == "motor_uart_speed_v1",
            "no adapter for the selected motor protocol");
    const bool speed = protocol == "motor_uart_speed_v1";
    const int accel = speed ? hw["motor_speed_accel_raw"].as<int>(0) : 0;
    require(accel >= 0 && accel <= 255, "motor_speed_accel_raw must be 0..255");
    return {hw["motor_port"].as<std::string>(), hw["motor_baud"].as<int>(),
            speed ? ActionMode::velocity : ActionMode::effort, static_cast<std::uint8_t>(accel)};
}

}  // namespace

ImuConfig load_imu_config(const std::filesystem::path& path)
{
    return parse_imu_config(YAML::LoadFile(path.string())["hardware"]);
}

MotorBusConfig load_motor_bus_config(const std::filesystem::path& path)
{
    return parse_motor_bus_config(YAML::LoadFile(path.string())["hardware"]);
}

PolicyConfig load_policy(const std::filesystem::path& path)
{
    auto doc = YAML::LoadFile(path.string());
    require(std::abs(doc["step_dt"].as<double>() - 0.02) < 1e-9, "policy requires a 20 ms step");
    const std::array<int, 2> ids{0, 1};
    const std::array<std::string, 2> names{"left_joint", "right_joint"};
    const auto actions = doc["actions"];
    require(actions.IsMap() && actions.size() == 1, "policy requires one joint action");
    const auto type = actions.begin()->first.as<std::string>();
    const bool velocity = type == "JointVelocityAction";
    require(velocity || type == "JointEffortAction", "unsupported policy action type: " + type);
    const auto action = actions.begin()->second;
    const auto offset = action["offset"];
    require((offset.IsScalar() ? offset.as<float>() == 0 : array<2>(offset) == Vec2{}) &&
            array<2, std::string>(action["joint_names"]) == names && array<2, int>(action["joint_ids"]) == ids &&
            array<2, int>(doc["joint_ids_map"]) == ids, "unsupported joint action contract");
    const float expected_scale = velocity ? max_wheel_velocity : max_joint_effort;
    const auto scale_node = action["scale"];
    const auto scale = scale_node.IsScalar() ? Vec2{scale_node.as<float>(), scale_node.as<float>()} : array<2>(scale_node);
    require(scale == Vec2{expected_scale, expected_scale}, "unexpected policy action scale");
    const auto clip = action["clip"];
    if (velocity && clip.IsSequence()) {
        const bool is_pair = clip.size() == 2 && clip[0].IsScalar();
        const auto bounds = Vec2{-max_wheel_velocity, max_wheel_velocity};
        require(clip.size() == 2 && array<2>(is_pair ? clip : clip[0]) == bounds &&
                (is_pair || array<2>(clip[1]) == bounds), "unsupported scaled velocity clip");
    } else {
        require(clip.IsNull(), "unsupported exported action clip");
    }
    if (!velocity) {
        require(array<2>(doc["stiffness"]) == Vec2{} && array<2>(doc["damping"]) == Vec2{},
                "effort policy requires zero PD gains");
    }

    auto obs = doc["observations"];
    const std::array<std::string, 5> order{"projected_gravity", "base_ang_vel", "joint_vel",
                                          "velocity_commands", "last_action"};
    require(obs.IsMap() && obs.size() == order.size(), "unexpected observation terms");
    auto key = order.begin();
    for (const auto& entry : obs) require(entry.first.as<std::string>() == *key++, "unexpected observation order");
    auto asset = obs["joint_vel"]["params"]["asset_cfg"];
    require(array<2, std::string>(asset["joint_names"]) == names && asset["preserve_order"].as<bool>(),
            "unexpected observation wheel order");
    require(obs["velocity_commands"]["params"]["command_name"].as<std::string>() == "base_velocity",
            "unexpected policy command term");
    return {observation_scale<3>(obs[order[0]], {1,1,1}), observation_scale<3>(obs[order[1]], {.2f,.2f,.2f}),
            observation_scale<2>(obs[order[2]], {.1f,.1f}), observation_scale<3>(obs[order[3]], {1,1,1}),
            observation_scale<2>(obs[order[4]], {1,1}), scale,
            velocity ? ActionMode::velocity : ActionMode::effort};
}

Config load_config(const std::filesystem::path& path, ConfigUse use)
{
    const auto doc = YAML::LoadFile(path.string());
    Config cfg{};
    cfg.model = path.parent_path() / doc["model"].as<std::string>();
    cfg.policy_yaml = path.parent_path() / doc["policy_config"].as<std::string>();
    cfg.socket_name = doc["control_socket"].as<std::string>();
    auto timing = doc["timing"];
    auto interval = [&](const char* name, int minimum, int maximum) {
        const int value = timing[name].as<int>();
        require(value >= minimum && value <= maximum, std::string("invalid timing value ") + name);
        return value * ms;
    };
    cfg.sensor_age = interval("sensor_age_ms", 20, 250);
    cfg.sensor_skew = interval("sensor_skew_ms", 1, static_cast<int>(cfg.sensor_age / ms));
    cfg.imu_period = timing["imu_period_ms"] ? interval("imu_period_ms", 1, 20) : 5 * ms;
    cfg.motor_control_period = timing["motor_control_period_ms"] ? interval("motor_control_period_ms", 1, 20) : 4 * ms;
    cfg.motor_period = interval("motor_period_ms", 4, 20);
    cfg.action_timeout = interval("action_timeout_ms", 25, 100);
    cfg.arm_timeout = interval("arm_timeout_ms", 100, 5000);
    cfg.arm_angle_deg = doc["safety"]["arm_tilt_deg"].as<float>();
    cfg.stop_angle_deg = doc["safety"]["stop_tilt_deg"].as<float>();
    require(cfg.arm_angle_deg > 0 && cfg.stop_angle_deg >= cfg.arm_angle_deg && cfg.stop_angle_deg < 90,
            "invalid tilt limits");
    auto commands = doc["commands"];
    cfg.command_range = {array<2>(commands["vx"]), array<2>(commands["vy"]), array<2>(commands["wz"])};
    for (const auto& range : cfg.command_range) {
        require(finite(range) && range[0] <= 0 && range[1] >= 0, "command ranges must include zero");
    }
    require(cfg.command_range[0] == Vec2{}, "vx must stay zero");
    cfg.command = array<3>(commands["initial"]);
    validate_command(cfg, cfg.command);
    cfg.policy = load_policy(cfg.policy_yaml);
    if (use == ConfigUse::offline) return cfg;

    auto hw = doc["hardware"];
    if (use == ConfigUse::hardware) {
        require(hw["confirmed"].as<bool>(false), "hardware disabled: confirm the hardware calibration and protocol first");
        require(hw["zero_enable_sequence_verified"].as<bool>(false), "verify current-mode/zero/enable ordering first");
    }
    const auto motor_bus = parse_motor_bus_config(hw);
    require(motor_bus.mode == cfg.policy.mode, "policy action type does not match configured motor_protocol");
    cfg.hardware = {parse_imu_config(hw), motor_bus,
                    {load_wheel(hw["left_joint"], motor_bus.mode), load_wheel(hw["right_joint"], motor_bus.mode)}};
    const auto& h = cfg.hardware;
    require(h.imu.imu_from_body.has_value(), "set the confirmed IMU mounting quaternion for hardware mode");
    require(h.imu.port != h.motor.port && h.wheels[0].id != h.wheels[1].id, "hardware ports and motor IDs must differ");
    require(h.imu.baud > 0 && h.motor.baud > 0 && 400LL * 1000 < h.motor.baud * (cfg.motor_period / ms),
            "motor UART bandwidth insufficient: two 8N1 requests and two responses need 400 bits per period plus margin");
    return cfg;
}

void validate_command(const Config& cfg, const Vec3& command)
{
    require(finite(command), "non-finite velocity command");
    for (std::size_t i = 0; i < command.size(); ++i) {
        require(command[i] >= cfg.command_range[i][0] && command[i] <= cfg.command_range[i][1],
                "velocity command out of configured range");
    }
}

bool synchronized(const ImuSample& imu, const MotorSample& motor, Stamp now, Stamp age, Stamp skew)
{
    const auto stamps = {imu.attitude_stamp, imu.gyro_stamp, motor.stamp[0], motor.stamp[1]};
    auto [oldest, newest] = std::minmax_element(stamps.begin(), stamps.end());
    return *oldest > 0 && *newest <= now && now - *oldest <= age && *newest - *oldest <= skew;
}

SensorTick SensorTickGate::check(const ImuSample& imu, const MotorSample& motor, Stamp now, Stamp age, Stamp skew)
{
    if (synchronized(imu, motor, now, age, skew)) {
        reset();
        return SensorTick::proceed;
    }
    // With every sample within the age window, full-snapshot skew can be retried once.
    if (!held_ && synchronized(imu, motor, now, age, age) &&
        std::abs(imu.attitude_stamp - imu.gyro_stamp) <= skew) {
        held_ = true;
        return SensorTick::hold;
    }
    return SensorTick::fault;
}

Quat quaternion_from_rpy(float roll_deg, float pitch_deg, float yaw_deg)
{
    const float r = roll_deg * deg / 2, p = pitch_deg * deg / 2, y = yaw_deg * deg / 2;
    return product(product({std::cos(y), 0, 0, std::sin(y)}, {std::cos(p), 0, std::sin(p), 0}),
                   {std::cos(r), std::sin(r), 0, 0});
}

Vec3 gravity_body(const Quat& world_from_imu, const Quat& imu_from_body)
{
    return inverse_rotate(product(unit(world_from_imu), unit(imu_from_body)), {0, 0, -1});
}

float tilt_degrees(const Vec3& gravity)
{
    return std::acos(std::clamp(-gravity[2], -1.f, 1.f)) / deg;
}

BodySample to_body(const ImuSample& imu, const MotorSample& motor, const Quat& imu_from_body,
                   const std::array<WheelConfig, 2>& wheels)
{
    require(finite(imu.imu_gyro_deg_s) && finite(motor.rpm), "non-finite sensor state");
    BodySample result{gravity_body(imu.world_from_imu, imu_from_body),
                      inverse_rotate(unit(imu_from_body), imu.imu_gyro_deg_s), {}};
    for (auto& x : result.gyro_rad_s) x *= deg;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        const auto& w = wheels[i];
        result.wheel_rad_s[i] = motor.rpm[i] * w.encoder_sign * (6 * deg);
    }
    return result;
}

PolicyAction process_action(const Vec2& raw, const PolicyConfig& config)
{
    require(finite(raw), "non-finite policy action");
    PolicyAction action{raw, {}};
    for (std::size_t i = 0; i < raw.size(); ++i) {
        if (config.mode == ActionMode::velocity) {
            action.previous[i] = std::clamp(raw[i], -1.f, 1.f);
            action.target[i] = action.previous[i] * config.action_scale[i];
        } else {
            action.target[i] = std::clamp(raw[i] * config.action_scale[i], -max_joint_effort, max_joint_effort);
        }
    }
    return action;
}

std::int16_t velocity_command(float rad_s, const WheelConfig& wheel)
{
    require(std::isfinite(rad_s) && std::abs(rad_s) <= max_wheel_velocity, "invalid wheel velocity target");
    constexpr double ticks_per_rad_s = 600.0 / 6.283185307179586;
    return static_cast<std::int16_t>(std::lround(rad_s * wheel.encoder_sign * ticks_per_rad_s));
}

std::int16_t current_command(float effort_nm, const WheelConfig& w)
{
    require(std::isfinite(effort_nm) && std::abs(effort_nm) <= max_joint_effort, "invalid motor effort");
    const double kt = w.joint_kt_nm_per_amp;
    const double amps = std::clamp(effort_nm * w.torque_sign / kt,
                                   -static_cast<double>(w.max_current_a), static_cast<double>(w.max_current_a));
    return static_cast<std::int16_t>((amps / w.amps_at_full_scale) * 32767);
}

const Observation& ObservationBuilder::push(const BodySample& body, const Vec3& command, const Vec2& previous)
{
    auto append = [&](auto values, const auto& scale, std::size_t offset) {
        require(finite(values), "non-finite observation term");
        const auto width = values.size();
        auto start = data_.begin() + offset;
        for (std::size_t i = 0; i < width; ++i) values[i] *= scale[i];
        if (initialized_) {
            std::move(start + width, start + 4 * width, start);
            std::copy(values.begin(), values.end(), start + 3 * width);
        } else {
            for (std::size_t i = 0; i < 4; ++i) std::copy(values.begin(), values.end(), start + i * width);
        }
    };
    append(body.gravity, config_.gravity_scale, 0);
    append(body.gyro_rad_s, config_.gyro_scale, 12);
    append(body.wheel_rad_s, config_.wheel_scale, 24);
    append(command, config_.command_scale, 32);
    append(previous, config_.previous_scale, 44);
    initialized_ = true;
    return data_;
}

}  // namespace balance
