#include "core.hpp"
#include "diagnostics.hpp"
#include "inference.hpp"
#include "uart.hpp"

#include <atomic>
#include <charconv>
#include <cmath>
#include <csignal>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <new>
#include <sstream>
#include <string_view>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <poll.h>
#include <type_traits>
#include <vector>

namespace balance {
namespace {

volatile std::sig_atomic_t interrupted = 0;
void signal_handler(int) { interrupted = 1; }
constexpr int max_timed_run_ms = 120000;

enum class Drive : std::uint8_t { off, zero, policy };
struct Target { Vec2 values{}; Stamp stamp{}; Drive drive{}; Stamp stop_at{}; };
struct MotorStatus { MotorSample sample{}; Stamp ready_since{}; bool tripped{}; };

// One writer per slot. Atomic payload bytes avoid races even when the sequence changes mid-read.
template <typename T>
struct alignas(64) Slot {
    static_assert(std::is_trivially_copyable_v<T>);
    static_assert(std::atomic<unsigned char>::is_always_lock_free);
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
    std::atomic<std::uint64_t> seq{0};
    std::array<std::atomic<unsigned char>, sizeof(T)> data{};

    void put(const T& value)
    {
        const auto* bytes = reinterpret_cast<const unsigned char*>(&value);
        seq.fetch_add(1);
        for (std::size_t i = 0; i < data.size(); ++i) data[i].store(bytes[i]);
        seq.fetch_add(1);
    }

    void read_latest(T& value) const
    {
        for (int attempt = 0; attempt < 3; ++attempt) {
            const auto before = seq.load();
            if (before == 0 || before % 2) continue;
            std::array<unsigned char, sizeof(T)> bytes{};
            for (std::size_t i = 0; i < data.size(); ++i) bytes[i] = data[i].load();
            if (seq.load() == before) {
                std::memcpy(&value, bytes.data(), bytes.size());
                return;
            }
        }
    }
};

struct Shared {
    Slot<ImuSample> imu;
    Slot<MotorStatus> motor;
    Slot<Target> target;
    std::atomic<bool> start_io{false};
    std::atomic<bool> stop{false};
};

bool running(const Shared& shared) { return !interrupted && !shared.stop.load(); }
bool fresh(Stamp stamp, Stamp now, Stamp age) { return stamp > 0 && stamp <= now && now - stamp <= age; }

class DryMotor final : public MotorIo {
public:
    MotorSample sample() override
    {
        const auto now = monotonic_now();
        return {{6, -12}, {now, now}, {}};
    }
    void enable_watchdog(std::size_t) override {}
    void select_current(std::size_t) override {}
    void select_velocity(std::size_t) override {}
    void confirm_velocity(std::size_t) override {}
    void enable(std::size_t) override {}
    void send_zero(std::size_t) override {}
    void send_target(std::size_t, float) override {}
    void disable(std::size_t) override {}
};

void imu_worker(Shared& shared, const Config& cfg, bool dry)
{
    std::optional<ImuUart> port;
    if (!dry) port.emplace(cfg.hardware.imu);
    auto next = monotonic_now();
    while (running(shared)) {
        sleep_until(next);
        if (!running(shared)) break;
        const auto now = monotonic_now();
        if (now < next) continue;
        if (dry) shared.imu.put({quaternion_from_rpy(0, 5, 0), {0, 15, 0}, now, now});
        else shared.imu.put(port->sample());
        const auto finish = monotonic_now();
        next += ((finish - next) / cfg.imu_period + 1) * cfg.imu_period;
    }
}

void motor_worker(Shared& shared, const Config& cfg, bool dry)
{
    std::optional<MotorUart> uart;
    DryMotor fake;
    if (!dry) uart.emplace(cfg.hardware);
    MotorIo& motors = dry ? static_cast<MotorIo&>(fake) : static_cast<MotorIo&>(*uart);
    const auto slot = cfg.motor_period / 2;
    const auto arm_complete = motor_arm_complete_phase(cfg.policy.mode);
    int phase = 0;
    std::size_t next_wheel = 0;
    Stamp next_tx = 0;
    MotorStatus status;
    Target target;
    Target pair;
    if (!stop_motors(motors, false, slot)) throw std::runtime_error("initial motor disable failed");
    Stamp next_check = monotonic_now();
    try {
        while (running(shared)) {
            status.sample = motors.sample();
            shared.target.read_latest(target);
            const auto now = monotonic_now();
            const auto has_fault = status.sample.fault[0] || status.sample.fault[1];
            const bool run_ended = target.stop_at && now >= target.stop_at;
            const bool timed_out = !run_ended && target.drive != Drive::off && !fresh(target.stamp, now, cfg.action_timeout);
            const bool allowed = !status.tripped && !has_fault && !timed_out && !run_ended && target.drive != Drive::off;
            if (!allowed) {
                status.tripped = status.tripped || has_fault || timed_out;
                if (phase != 0) {
                    if (!stop_motors(motors, phase >= motor_current_ready_phase, slot)) status.tripped = true;
                    phase = 0;
                    next_wheel = 0;
                    status.ready_since = 0;
                    next_tx = monotonic_now();
                }
            } else if (now >= next_tx) {
                if (phase < arm_complete) {
                    motor_arm_step(motors, phase);
                    if (++phase == arm_complete) status.ready_since = monotonic_now();
                } else {
                    if (next_wheel == 0) pair = target;
                    const bool send_policy = target.drive == Drive::policy && pair.drive == Drive::policy &&
                                             fresh(pair.stamp, now, cfg.action_timeout);
                    if (send_policy) motors.send_target(next_wheel, pair.values[next_wheel]);
                    else motors.send_zero(next_wheel);
                    next_wheel ^= 1;
                }
                next_tx = now + slot;
            }
            shared.motor.put(status);
            const auto after_io = monotonic_now();
            if (after_io >= next_check) {
                next_check += ((after_io - next_check) / cfg.motor_control_period + 1) * cfg.motor_control_period;
            }
            auto wake = allowed ? std::min(next_tx, next_check) : next_check;
            if (allowed && target.stop_at) wake = std::min(wake, target.stop_at);
            if (uart) uart->wait_for_feedback_or_deadline(wake);
            else sleep_until(wake);
        }
    } catch (...) {
        stop_motors(motors, phase >= motor_current_ready_phase, slot);
        throw;
    }
    if (phase && !stop_motors(motors, phase >= motor_current_ready_phase, slot)) throw std::runtime_error("motor disable failed");
}

class Workers {
public:
    explicit Workers(Shared& shared) : shared_(shared) {}
    ~Workers() { join(); }
    using Worker = void (*)(Shared&, const Config&, bool);
    void start(std::size_t index, Worker fn, const Config& cfg, bool dry, int inherited_fd)
    {
        const pid_t parent = getpid();
        const pid_t pid = fork();
        if (pid < 0) throw std::system_error(errno, std::generic_category(), "fork");
        if (pid == 0) {
            if (inherited_fd >= 0) close(inherited_fd);
            if (prctl(PR_SET_PDEATHSIG, SIGTERM) || getppid() != parent) _exit(1);
            try {
                while (running(shared_) && !shared_.start_io.load()) sleep_until(monotonic_now() + 2 * ms);
                if (running(shared_)) fn(shared_, cfg, dry);
            }
            catch (const std::exception& e) {
                std::cerr << (index == 0 ? "IMU worker: " : "motor worker: ") << e.what() << '\n';
                shared_.stop.store(true);
                _exit(1);
            }
            _exit(0);
        }
        pids_[index] = pid;
    }
    bool lost()
    {
        for (auto& pid : pids_) {
            if (pid > 0 && waitpid(pid, nullptr, WNOHANG) == pid) {
                pid = -1;
                return true;
            }
        }
        return false;
    }
    bool join()
    {
        shared_.target.put({});
        shared_.stop.store(true);
        bool ok = true;
        for (auto& pid : pids_) {
            if (pid <= 0) continue;
            int status = 0;
            pid_t result;
            do { result = waitpid(pid, &status, 0); } while (result < 0 && errno == EINTR);
            ok = ok && result == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0;
            pid = -1;
        }
        return ok;
    }
private:
    Shared& shared_;
    std::array<pid_t, 2> pids_{-1, -1};
};

struct Address {
    sockaddr_un value{};
    socklen_t size{};
    explicit Address(const std::string& name)
    {
        if (name.empty() || name.size() >= sizeof(value.sun_path)) throw std::runtime_error("invalid control socket name");
        value.sun_family = AF_UNIX;
        name.copy(value.sun_path + 1, name.size());
        size = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size());
    }
};

std::string socket_name(const Config& cfg) { return cfg.socket_name + "." + std::to_string(getuid()); }

class ControlSocket {
public:
    explicit ControlSocket(const std::string& name, bool credential_check)
    {
        const Address address(name);
        fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        const int enabled = 1;
        if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "create control socket");
        if ((credential_check && setsockopt(fd_, SOL_SOCKET, SO_PASSCRED, &enabled, sizeof(enabled))) ||
            bind(fd_, reinterpret_cast<const sockaddr*>(&address.value), address.size)) {
            const auto error = errno;
            close(fd_);
            throw std::system_error(error, std::generic_category(), "bind control socket");
        }
    }
    ~ControlSocket() { close(fd_); }
    ControlSocket(const ControlSocket&) = delete;
    ControlSocket& operator=(const ControlSocket&) = delete;
    int fd() const { return fd_; }

    template <typename Command>
    void pump(Command command)
    {
        // Bound the number of commands handled within one policy tick.
        for (int i = 0; i < 4; ++i) {
            alignas(cmsghdr) char credentials[CMSG_SPACE(sizeof(ucred))]{};
            char input[128]{};
            sockaddr_un source{};
            iovec buffer{input, sizeof(input)};
            msghdr message{};
            message.msg_name = &source;
            message.msg_namelen = sizeof(source);
            message.msg_iov = &buffer;
            message.msg_iovlen = 1;
            message.msg_control = credentials;
            message.msg_controllen = sizeof(credentials);
            const auto n = recvmsg(fd_, &message, 0);
            if (n < 0) return;
            if (message.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) continue;
            const auto* cmsg = CMSG_FIRSTHDR(&message);
            if (!cmsg || cmsg->cmsg_level != SOL_SOCKET || cmsg->cmsg_type != SCM_CREDENTIALS ||
                cmsg->cmsg_len < CMSG_LEN(sizeof(ucred))) continue;
            ucred peer{};
            std::memcpy(&peer, CMSG_DATA(cmsg), sizeof(peer));
            if (peer.uid != getuid()) continue;
            auto reply = command(std::string_view(input, n));
            sendto(fd_, reply.data(), reply.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&source), message.msg_namelen);
        }
    }
private:
    int fd_;
};

int ctl(const Config& cfg, const std::string& command)
{
    const Address remote(socket_name(cfg));
    ControlSocket client("balance-car-ctl." + std::to_string(getpid()), false);
    if (connect(client.fd(), reinterpret_cast<const sockaddr*>(&remote.value), remote.size) < 0 ||
        send(client.fd(), command.data(), command.size(), 0) < 0)
        throw std::system_error(errno, std::generic_category(), "send control command");
    pollfd pfd{client.fd(), POLLIN, 0};
    if (poll(&pfd, 1, 1000) != 1) throw std::runtime_error("no reply from controller");
    char response[512];
    const auto n = recv(client.fd(), response, sizeof(response), 0);
    if (n <= 0) throw std::runtime_error("no control response");
    std::string_view reply(response, n);
    std::cout << reply << '\n';
    return reply.substr(0, 5) == "error" ? 1 : 0;
}

enum class State { disarmed, arming, running, fault };

const char* state_name(State state)
{
    switch (state) {
    case State::disarmed: return "disarmed";
    case State::arming: return "arming";
    case State::running: return "running";
    case State::fault: return "fault";
    }
    return "unknown";
}

std::string sensor_timing(const ImuSample& imu, const MotorSample& motor, Stamp now, const Config& cfg)
{
    const std::array<Stamp, 4> stamps{imu.attitude_stamp, imu.gyro_stamp, motor.stamp[0], motor.stamp[1]};
    const std::array<const char*, 4> names{"attitude", "gyro", "left_rpm", "right_rpm"};
    std::ostringstream out;
    out << std::fixed << std::setprecision(2);
    for (std::size_t i = 0; i < stamps.size(); ++i) {
        out << ' ' << names[i] << "_age_ms=";
        if (stamps[i] > 0) out << (now - stamps[i]) / double(ms);
        else out << "missing";
    }
    const auto [oldest, newest] = std::minmax_element(stamps.begin(), stamps.end());
    out << " skew_ms=";
    if (*oldest > 0) out << (*newest - *oldest) / double(ms);
    else out << "missing";
    out << " age_limit_ms=" << cfg.sensor_age / ms << " skew_limit_ms=" << cfg.sensor_skew / ms;
    return out.str();
}

std::string tilt_details(float tilt, float limit)
{
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << " tilt_deg=" << tilt << " tilt_limit_deg=" << limit;
    return out.str();
}

struct Stats {
    Stamp max_wake{}, max_compute{};
    unsigned long overruns{}, sensor_holds{};
    std::string report() const
    {
        std::ostringstream out;
        out << " wake_max_ms=" << max_wake / double(ms) << " compute_max_ms=" << max_compute / double(ms)
            << " overruns=" << overruns << " sensor_holds=" << sensor_holds;
        return out.str();
    }
};

void print_dry(const Observation& obs, const Vec2& raw, const PolicyAction& action, ActionMode mode, Stamp elapsed)
{
    auto print = [](const char* name, auto begin, auto end) {
        std::cout << ' ' << name << "=[";
        for (auto it = begin; it != end; ++it) std::cout << (it == begin ? "" : ",") << *it;
        std::cout << ']';
    };
    std::cout << std::setprecision(9) << "obs_shape=[1,52]";
    print("projected_gravity", obs.begin(), obs.begin() + 12);
    print("base_ang_vel", obs.begin() + 12, obs.begin() + 24);
    print("joint_vel", obs.begin() + 24, obs.begin() + 32);
    print("velocity_commands", obs.begin() + 32, obs.begin() + 44);
    print("last_action", obs.begin() + 44, obs.end());
    print("raw_action", raw.begin(), raw.end());
    if (mode == ActionMode::velocity) {
        print("clipped_action", action.previous.begin(), action.previous.end());
        print("target_wheel_velocity_rad_s", action.target.begin(), action.target.end());
    } else {
        print("joint_effort_Nm", action.target.begin(), action.target.end());
    }
    std::cout << " compute_ms=" << elapsed / double(ms) << '\n';
}

int control(Shared& shared, const Config& cfg, bool dry, int steps)
{
    std::optional<ControlSocket> server;
    if (!dry) server.emplace(socket_name(cfg), true);
    Workers workers(shared);
    const int fd = server ? server->fd() : -1;
    workers.start(0, imu_worker, cfg, dry, fd);
    workers.start(1, motor_worker, cfg, dry, fd);
    Inference inference(cfg.model);
    ObservationBuilder observation(cfg.policy);
    for (int i = 0; i < 3; ++i) {
        ObservationBuilder warmup(cfg.policy);
        const auto& sample = warmup.push({{0, 0, -1}, {}, {}}, {}, {});
        process_action(inference.run(sample), cfg.policy);
    }
    shared.start_io.store(true);

    auto wheels = cfg.hardware.wheels;
    const Quat mount = dry ? Quat{1, 0, 0, 0} : cfg.hardware.imu.imu_from_body.value();
    if (dry) for (auto& wheel : wheels) wheel.encoder_sign = 1;
    Vec2 previous{};
    Vec3 command = cfg.command;
    State state = dry ? State::arming : State::disarmed;
    Stats stats;
    std::string fault;
    int completed = 0;
    auto next = monotonic_now();
    auto arm_at = next;
    Stamp rearm_after = 0;
    Stamp run_duration = 0;
    Stamp stop_at = 0;
    ImuSample imu;
    MotorStatus motor;
    SensorTickGate sensor_gate;
    auto deactivate = [&](State new_state) {
        shared.target.put({});
        rearm_after = monotonic_now() + 4 * cfg.motor_period;
        state = new_state;
        command = cfg.command;
        previous = {};
        observation.reset();
        sensor_gate.reset();
        run_duration = 0;
        stop_at = 0;
    };
    auto fail = [&](std::string reason) {
        if (state == State::fault) return;
        deactivate(State::fault);
        fault = std::move(reason);
        std::cerr << "fault: " << fault << '\n';
    };

    while (running(shared) && (!dry || completed < steps)) {
        sleep_until(next);
        if (!running(shared)) break;
        const auto tick = next;
        const auto start = monotonic_now();
        if (start < tick) continue;
        next += period;
        if (workers.lost()) throw std::runtime_error("I/O worker stopped");
        stats.max_wake = std::max(stats.max_wake, start - tick);
        if (start >= next) {
            ++stats.overruns;
            next += ((start - next) / period + 1) * period;
            if (state == State::running || state == State::arming) fail("missed control tick");
        }

        shared.imu.read_latest(imu);
        shared.motor.read_latest(motor);
        const auto now = monotonic_now();
        const bool imu_fresh = fresh(imu.attitude_stamp, now, cfg.sensor_age) && fresh(imu.gyro_stamp, now, cfg.sensor_age) &&
                               std::abs(imu.attitude_stamp - imu.gyro_stamp) <= cfg.sensor_skew;
        float tilt = 180;
        if (imu_fresh) {
            try { tilt = tilt_degrees(gravity_body(imu.world_from_imu, mount)); }
            catch (const std::exception& e) { if (state != State::disarmed) fail(e.what()); }
        }
        if (motor.tripped || motor.sample.fault[0] || motor.sample.fault[1]) fail("motor communication or driver fault");
        if (state == State::running && stop_at && now >= stop_at) deactivate(State::disarmed);

        if (server) server->pump([&](std::string_view request) -> std::string {
            if (request == "status") return std::string(state_name(state)) + stats.report() + " " + fault;
            if (request == "telemetry") {
                std::ostringstream out;
                out << state_name(state) << sensor_timing(imu, motor.sample, now, cfg)
                    << std::fixed << std::setprecision(3) << " tilt_deg=" << tilt;
                const std::array<const char*, 2> wheel{"left", "right"};
                for (std::size_t i = 0; i < wheel.size(); ++i) {
                    out << ' ' << wheel[i] << "_rpm=" << motor.sample.rpm[i]
                        << ' ' << wheel[i] << "_current_a=" << motor.sample.current_raw[i] * (4.0 / 32767)
                        << ' ' << wheel[i] << "_temp_c=" << int(motor.sample.temperature_c[i]);
                }
                return out.str();
            }
            if (request == "stop") { shared.target.put({}); shared.stop.store(true); return "ok stopping"; }
            if (request == "estop") { fail("emergency stop requested"); return "ok emergency stop latched"; }
            if (request == "disarm") {
                if (state != State::fault) deactivate(State::disarmed);
                return "ok output disabled";
            }
            if (request == "arm" || request.substr(0, 8) == "arm-for ") {
                if (state == State::fault) return "error fault latched: " + fault;
                if (state != State::disarmed || now < rearm_after || motor.ready_since != 0)
                    return "error arm requires disarmed state and stopped drive";
                if (!imu_fresh) return "error arm requires fresh synchronized IMU";
                if (tilt > cfg.arm_angle_deg) return "error excessive arm tilt:" + tilt_details(tilt, cfg.arm_angle_deg);
                if (request != "arm") {
                    const auto duration = request.substr(8);
                    const char* end = duration.data() + duration.size();
                    int duration_ms = 0;
                    const auto parsed = std::from_chars(duration.data(), end, duration_ms);
                    if (parsed.ec != std::errc{} || parsed.ptr != end || duration_ms < 100 || duration_ms > max_timed_run_ms)
                        return "error arm-for duration must be 100.." + std::to_string(max_timed_run_ms) + " ms";
                    run_duration = duration_ms * ms;
                }
                arm_at = now;
                state = State::arming;
                return cfg.policy.mode == ActionMode::velocity ? "ok arming with zero setpoints" : "ok arming with zero torque";
            }
            if (request.substr(0, 4) == "cmd ") {
                if (state != State::running) return "error velocity command requires running state";
                std::istringstream input{std::string(request.substr(4))};
                Vec3 value{};
                std::string extra;
                if (!(input >> value[1] >> value[2]) || (input >> extra)) return "error expected cmd VY WZ";
                try { validate_command(cfg, value); }
                catch (const std::exception& e) { return std::string("error ") + e.what(); }
                command = value;
                return "ok command updated";
            }
            return "error invalid command";
        });
        if (!running(shared)) break;

        if (state == State::arming) {
            if (!imu_fresh && dry && now - arm_at < cfg.arm_timeout) continue;
            if (!imu_fresh || tilt > cfg.arm_angle_deg || now - arm_at >= cfg.arm_timeout) {
                fail("arming timeout, stale IMU or excessive tilt:" + sensor_timing(imu, motor.sample, now, cfg));
            } else if (motor.ready_since && motor.sample.stamp[0] > motor.ready_since &&
                       motor.sample.stamp[1] > motor.ready_since &&
                       synchronized(imu, motor.sample, now, cfg.sensor_age, cfg.sensor_skew)) {
                state = State::running;
                if (run_duration) stop_at = now + run_duration;
            } else {
                shared.target.put({{}, start, Drive::zero});
            }
        }
        if (state == State::running) {
            try {
                const auto sensor_tick = sensor_gate.check(imu, motor.sample, now, cfg.sensor_age, cfg.sensor_skew);
                if (sensor_tick == SensorTick::fault)
                    throw std::runtime_error("missing, stale or unsynchronized sensors:" +
                                             sensor_timing(imu, motor.sample, now, cfg));
                if (!motor.ready_since)
                    throw std::runtime_error("motor drive not ready during policy control:" +
                                             sensor_timing(imu, motor.sample, now, cfg));
                if (tilt > cfg.stop_angle_deg)
                    throw std::runtime_error("excessive tilt during policy control:" + tilt_details(tilt, cfg.stop_angle_deg));
                if (sensor_tick == SensorTick::hold) {
                    ++stats.sensor_holds;
                    continue;
                }
                const auto body = to_body(imu, motor.sample, mount, wheels);
                const auto& obs = observation.push(body, command, previous);
                const auto raw = inference.run(obs);
                const auto action = process_action(raw, cfg.policy);
                const auto finish = monotonic_now();
                stats.max_compute = std::max(stats.max_compute, finish - start);
                if (finish >= tick + period) {
                    ++stats.overruns;
                    throw std::runtime_error("inference/control deadline exceeded");
                }
                if (!running(shared)) break;
                if (stop_at && finish >= stop_at) {
                    deactivate(State::disarmed);
                    continue;
                }
                shared.target.put({action.target, start, Drive::policy, stop_at});
                previous = action.previous;
                ++completed;
                if (dry) print_dry(obs, raw, action, cfg.policy.mode, finish - start);
            } catch (const std::exception& e) { fail(e.what()); }
        }
        if (dry && state == State::fault) break;
    }
    const bool incomplete_dry_run = dry && !interrupted && completed < steps;
    const bool clean = workers.join();
    std::cout << (dry ? "dry-run" : "controller") << " cycles=" << completed << stats.report() << '\n';
    return !clean || incomplete_dry_run || state == State::fault ? 1 : 0;
}

}  // namespace
}  // namespace balance

int main(int argc, char** argv)
{
    using namespace balance;
    try {
        std::filesystem::path config_path = "deployment.example.yaml";
        bool dry = true, inspect = false;
        bool explicit_dry = false, explicit_hardware = false, explicit_steps = false;
        bool imu_probe = false, zero_bench = false;
        int steps = 8;
        std::string command;
        std::vector<int> motor_probe_ids;
        for (int i = 1; i < argc; ++i) {
            const std::string_view arg(argv[i]);
            auto value = [&]() {
                if (++i == argc) throw std::runtime_error("missing option value");
                return std::string(argv[i]);
            };
            if (arg == "--config") config_path = value();
            else if (arg == "--dry-run") explicit_dry = true;
            else if (arg == "--hardware") explicit_hardware = true;
            else if (arg == "--probe-imu") imu_probe = true;
            else if (arg == "--bench-zero-motors") zero_bench = true;
            else if (arg == "--probe-motor") {
                const auto id = value();
                std::size_t parsed = 0;
                const int number = std::stoi(id, &parsed);
                if (parsed != id.size() || number < 1 || number > 255)
                    throw std::runtime_error("probe motor ID must be an integer from 1 to 255");
                motor_probe_ids.push_back(number);
            }
            else if (arg == "--steps") {
                explicit_steps = true;
                const auto count = value();
                std::size_t parsed = 0;
                steps = std::stoi(count, &parsed);
                if (parsed != count.size() || steps < 1) throw std::runtime_error("steps must be a positive integer");
            } else if (arg == "--check-model") inspect = true;
            else if (arg == "ctl") {
                command = value();
                if (command == "cmd") {
                    const auto vy = value(), wz = value();
                    command += " " + vy + " " + wz;
                }
                if (command == "arm-for") command += " " + value();
            } else if (arg == "--help" || arg == "-h") {
                std::cout << "balance_car [--config FILE] [--dry-run --steps N | --check-model | --hardware]\n"
                             "balance_car [--config FILE] --probe-imu [--steps N]\n"
                             "balance_car [--config FILE] --probe-motor ID [--probe-motor ID]\n"
                             "balance_car [--config FILE] --bench-zero-motors\n"
                             "balance_car [--config FILE] ctl status|telemetry|arm|arm-for MS|disarm|estop|stop|cmd VY WZ\n";
                return 0;
            } else throw std::runtime_error("unknown option: " + std::string(arg));
        }
        const bool motor_probe = !motor_probe_ids.empty();
        if (static_cast<int>(explicit_hardware) + explicit_dry + inspect + imu_probe + motor_probe + zero_bench +
                !command.empty() > 1 ||
            (explicit_steps && (explicit_hardware || inspect || motor_probe || zero_bench || !command.empty())))
            throw std::runtime_error("choose one operating mode; --steps applies to dry-run or IMU probe");
        if (imu_probe) return probe_imu(load_imu_config(config_path), steps);
        if (motor_probe) return probe_motor(load_motor_bus_config(config_path), motor_probe_ids);
        dry = !explicit_hardware;
        const auto use = explicit_hardware ? ConfigUse::hardware : zero_bench ? ConfigUse::zero_bench : ConfigUse::offline;
        const auto cfg = load_config(config_path, use);
        if (!command.empty()) return ctl(cfg, command);
        if (inspect) {
            Inference model(cfg.model);
            std::cout << "ONNX input float32[1,52], output float32[1,2], policy_action="
                      << (cfg.policy.mode == ActionMode::velocity ? "joint_velocity" : "joint_effort") << '\n';
            return 0;
        }
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);
        if (zero_bench) return bench_zero_motors(cfg, interrupted);
        void* memory = mmap(nullptr, sizeof(Shared), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
        if (memory == MAP_FAILED) throw std::system_error(errno, std::generic_category(), "shared memory");
        auto* shared = new (memory) Shared{};
        try {
            const int status = control(*shared, cfg, dry, steps);
            shared->~Shared();
            munmap(memory, sizeof(Shared));
            return status;
        } catch (...) {
            shared->~Shared();
            munmap(memory, sizeof(Shared));
            throw;
        }
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        return 1;
    }
}
