#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

namespace balance {

using Vec2 = std::array<float, 2>;
using Vec3 = std::array<float, 3>;
using Quat = std::array<float, 4>;  // w, x, y, z
using Observation = std::array<float, 52>;
using Stamp = std::int64_t;
constexpr Stamp ms = 1000000;
constexpr Stamp period = 20 * ms;
constexpr float max_joint_effort = 0.15f;
constexpr float max_wheel_velocity = 29.f;

enum class ActionMode { effort, velocity };

struct PolicyConfig {
    Vec3 gravity_scale, gyro_scale;
    Vec2 wheel_scale;
    Vec3 command_scale;
    Vec2 previous_scale, action_scale;
    ActionMode mode{};
};

struct PolicyAction {
    Vec2 previous, target;
};

struct WheelConfig {
    int id, encoder_sign, torque_sign;
    float joint_kt_nm_per_amp, amps_at_full_scale, max_current_a;
};

struct ImuConfig {
    std::string port;
    int baud;
    std::optional<Quat> imu_from_body;
};

struct MotorBusConfig {
    std::string port;
    int baud;
    ActionMode mode{};
    std::uint8_t speed_accel{};
};

struct HardwareConfig {
    ImuConfig imu;
    MotorBusConfig motor;
    std::array<WheelConfig, 2> wheels;
};

struct Config {
    std::filesystem::path model, policy_yaml;
    std::string socket_name;
    Stamp sensor_age, sensor_skew, action_timeout, imu_period, motor_control_period, motor_period, arm_timeout;
    float arm_angle_deg, stop_angle_deg;
    std::array<Vec2, 3> command_range;
    Vec3 command;
    PolicyConfig policy;
    HardwareConfig hardware{};
};

struct ImuSample {
    Quat world_from_imu{};
    Vec3 imu_gyro_deg_s{};
    Stamp attitude_stamp{}, gyro_stamp{};
};

struct MotorSample {
    Vec2 rpm{};
    std::array<Stamp, 2> stamp{};
    std::array<std::uint8_t, 2> fault{};
    std::array<std::int16_t, 2> current_raw{};
    std::array<std::uint8_t, 2> temperature_c{};
};

struct BodySample {
    Vec3 gravity, gyro_rad_s;
    Vec2 wheel_rad_s;
};

PolicyConfig load_policy(const std::filesystem::path& path);
ImuConfig load_imu_config(const std::filesystem::path& path);
MotorBusConfig load_motor_bus_config(const std::filesystem::path& path);
enum class ConfigUse { offline, zero_bench, hardware };
Config load_config(const std::filesystem::path& path, ConfigUse use);
void validate_command(const Config& config, const Vec3& command);
bool synchronized(const ImuSample&, const MotorSample&, Stamp now, Stamp age, Stamp skew);

enum class SensorTick { proceed, hold, fault };

class SensorTickGate {
public:
    SensorTick check(const ImuSample&, const MotorSample&, Stamp now, Stamp age, Stamp skew);
    void reset() { held_ = false; }
private:
    bool held_ = false;
};

Quat quaternion_from_rpy(float roll_deg, float pitch_deg, float yaw_deg);
BodySample to_body(const ImuSample&, const MotorSample&, const Quat& imu_from_body,
                   const std::array<WheelConfig, 2>& wheels);
Vec3 gravity_body(const Quat& world_from_imu, const Quat& imu_from_body);
float tilt_degrees(const Vec3& gravity);
PolicyAction process_action(const Vec2& raw, const PolicyConfig& config);
std::int16_t current_command(float effort_nm, const WheelConfig& wheel);
std::int16_t velocity_command(float rad_s, const WheelConfig& wheel);

class ObservationBuilder {
public:
    explicit ObservationBuilder(const PolicyConfig& config) : config_(config) {}
    const Observation& push(const BodySample&, const Vec3& command, const Vec2& last_action);
    void reset() { initialized_ = false; }
private:
    PolicyConfig config_;
    Observation data_{};
    bool initialized_ = false;
};

}  // namespace balance
