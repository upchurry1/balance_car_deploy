#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>
#include <termios.h>

#include "../deploy/wire.hpp"

namespace {

constexpr uint8_t CMD_DRIVE = 0x64;
constexpr uint8_t CMD_DRIVE_FEEDBACK = 0x65;
constexpr uint8_t CMD_QUERY_OTHER = 0x74;
constexpr uint8_t CMD_QUERY_OTHER_FEEDBACK = 0x75;
constexpr uint8_t CMD_QUERY_MODE = 0x75;
constexpr uint8_t CMD_QUERY_MODE_FEEDBACK = 0x76;
constexpr uint8_t CMD_MODE = 0xA0;
constexpr uint8_t CMD_MODE_FEEDBACK = 0xA1;
constexpr uint8_t CMD_VERSION = 0xFD;

constexpr uint8_t MODE_CURRENT = 0x01;
constexpr uint8_t MODE_SPEED = 0x02;
constexpr uint8_t MODE_POSITION = 0x03;
constexpr uint8_t MODE_ENABLE = 0x08;
constexpr uint8_t MODE_DISABLE = 0x09;

std::atomic_bool g_running{true};

struct MotorObservation {
    uint8_t id = 0;
    bool has_speed = false;
    bool has_position = false;
    bool has_current = false;
    bool has_temperature = false;
    double speed_rpm = 0.0;
    double position_deg = 0.0;
    double current_amp = 0.0;
    uint8_t temperature_c = 0;
    uint8_t fault = 0;
};

void handle_signal(int)
{
    g_running = false;
}

speed_t baud_to_flag(int baud)
{
    switch (baud) {
        case 2400: return B2400;
        case 4800: return B4800;
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default:
            throw std::runtime_error("Unsupported baud rate: " + std::to_string(baud));
    }
}

int open_serial(const std::string& dev, int baud)
{
    int fd = open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        std::cerr << "open " << dev << " failed: " << std::strerror(errno) << "\n";
        return -1;
    }

    termios tty{};
    if (tcgetattr(fd, &tty) != 0) {
        std::cerr << "tcgetattr failed: " << std::strerror(errno) << "\n";
        close(fd);
        return -1;
    }

    cfmakeraw(&tty);
    speed_t speed = baud_to_flag(baud);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);

    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;

    tcflush(fd, TCIOFLUSH);
    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        std::cerr << "tcsetattr failed: " << std::strerror(errno) << "\n";
        close(fd);
        return -1;
    }

    return fd;
}

using balance::wire::crc8_maxim;

std::vector<uint8_t> make_frame(uint8_t id,
                                uint8_t cmd,
                                uint8_t d2 = 0,
                                uint8_t d3 = 0,
                                uint8_t d4 = 0,
                                uint8_t d5 = 0,
                                uint8_t d6 = 0,
                                uint8_t d7 = 0,
                                uint8_t d8 = 0)
{
    std::vector<uint8_t> frame{id, cmd, d2, d3, d4, d5, d6, d7, d8, 0};
    frame[9] = crc8_maxim(frame.data(), 9);
    return frame;
}

std::vector<uint8_t> make_mode_frame(uint8_t id, uint8_t mode)
{
    return make_frame(id, CMD_MODE, mode);
}

std::vector<uint8_t> make_drive_frame(uint8_t id, uint16_t value, uint8_t accel, bool brake)
{
    return make_frame(id,
                      CMD_DRIVE,
                      static_cast<uint8_t>((value >> 8) & 0xFF),
                      static_cast<uint8_t>(value & 0xFF),
                      0,
                      0,
                      accel,
                      brake ? 0xFF : 0x00,
                      0);
}

std::vector<uint8_t> make_query_frame(uint8_t id, uint8_t cmd)
{
    return make_frame(id, cmd);
}

std::string hex_bytes(const std::vector<uint8_t>& data)
{
    std::ostringstream oss;
    oss << std::hex << std::uppercase << std::setfill('0');
    for (size_t i = 0; i < data.size(); ++i) {
        if (i) {
            oss << ' ';
        }
        oss << std::setw(2) << static_cast<int>(data[i]);
    }
    return oss.str();
}

bool write_all(int fd, const std::vector<uint8_t>& frame, bool dry_run, bool log_tx)
{
    if (dry_run || log_tx) {
        std::cout << "TX " << hex_bytes(frame) << "\n";
    }
    if (dry_run) {
        return true;
    }

    size_t sent = 0;
    while (sent < frame.size()) {
        ssize_t n = write(fd, frame.data() + sent, frame.size() - sent);
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        std::cerr << "write failed: " << std::strerror(errno) << "\n";
        return false;
    }

    tcdrain(fd);
    return true;
}

int16_t int16_be(uint8_t hi, uint8_t lo)
{
    return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}

uint16_t uint16_be(uint8_t hi, uint8_t lo)
{
    return static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}

int32_t int32_be(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3)
{
    return static_cast<int32_t>((static_cast<uint32_t>(b0) << 24) |
                                (static_cast<uint32_t>(b1) << 16) |
                                (static_cast<uint32_t>(b2) << 8) |
                                static_cast<uint32_t>(b3));
}

double position_raw_to_deg(uint16_t raw)
{
    return raw * 360.0 / 32767.0;
}

double current_raw_to_amp(int16_t raw)
{
    return raw * 4.0 / 32767.0;
}

MotorObservation* find_observation(std::vector<MotorObservation>& observations, uint8_t id)
{
    for (auto& observation : observations) {
        if (observation.id == id) {
            return &observation;
        }
    }
    return nullptr;
}

void print_value_or_na(bool valid, double value, const char* unit, int precision)
{
    if (!valid) {
        std::cout << "NA";
        return;
    }
    std::cout << std::fixed << std::setprecision(precision) << value << unit;
}

void print_observation(const MotorObservation& observation)
{
    std::cout << "id=" << static_cast<int>(observation.id)
              << " speed=";
    print_value_or_na(observation.has_speed, observation.speed_rpm, "rpm", 1);

    std::cout << " position=";
    print_value_or_na(observation.has_position, observation.position_deg, "deg", 2);

    std::cout << " current=";
    print_value_or_na(observation.has_current, observation.current_amp, "A", 3);

    std::cout << " temp=";
    if (observation.has_temperature) {
        std::cout << static_cast<int>(observation.temperature_c) << "C";
    } else {
        std::cout << "NA";
    }

    std::cout << " fault=0x" << std::hex << std::uppercase << std::setw(2)
              << std::setfill('0') << static_cast<int>(observation.fault)
              << std::dec << std::setfill(' ') << "\n";
}

void update_observation(const uint8_t* frame, MotorObservation& observation)
{
    uint8_t cmd = frame[1];

    if (cmd == CMD_DRIVE_FEEDBACK) {
        int16_t speed_raw = int16_be(frame[2], frame[3]);
        int16_t current_raw = int16_be(frame[4], frame[5]);
        observation.speed_rpm = speed_raw / 10.0;
        observation.current_amp = current_raw_to_amp(current_raw);
        observation.temperature_c = frame[7];
        observation.fault = frame[8];
        observation.has_speed = true;
        observation.has_current = true;
        observation.has_temperature = true;
        print_observation(observation);
    } else if (cmd == CMD_QUERY_OTHER_FEEDBACK) {
        int32_t mileage = int32_be(frame[2], frame[3], frame[4], frame[5]);
        uint16_t pos16 = uint16_be(frame[6], frame[7]);
        double pos_deg = position_raw_to_deg(pos16);
        observation.position_deg = mileage * 360.0 + pos_deg;
        observation.fault = frame[8];
        observation.has_position = true;
        print_observation(observation);
    }
}

void poll_rx(int fd,
             std::vector<uint8_t>& rx,
             const std::vector<uint8_t>& ids,
             std::vector<MotorObservation>& observations)
{
    uint8_t tmp[128];
    while (true) {
        ssize_t n = read(fd, tmp, sizeof(tmp));
        if (n > 0) {
            rx.insert(rx.end(), tmp, tmp + n);
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            break;
        }
        if (n < 0) {
            std::cerr << "read failed: " << std::strerror(errno) << "\n";
        }
        break;
    }

    while (rx.size() >= 10) {
        bool parsed = false;
        for (size_t offset = 0; offset + 10 <= rx.size(); ++offset) {
            const uint8_t* frame = rx.data() + offset;
            bool id_ok = false;
            for (uint8_t id : ids) {
                if (frame[0] == id) {
                    id_ok = true;
                    break;
                }
            }

            if (id_ok && crc8_maxim(frame, 9) == frame[9]) {
                MotorObservation* observation = find_observation(observations, frame[0]);
                if (observation) {
                    update_observation(frame, *observation);
                }
                rx.erase(rx.begin(), rx.begin() + static_cast<long>(offset + 10));
                parsed = true;
                break;
            }
        }

        if (!parsed) {
            rx.erase(rx.begin());
        }
    }
}

std::vector<uint8_t> parse_ids(const std::string& text)
{
    std::vector<uint8_t> ids;
    std::stringstream ss(text);
    std::string item;
    while (std::getline(ss, item, ',')) {
        int id = std::stoi(item);
        if (id < 1 || id > 255) {
            throw std::runtime_error("motor id out of range: " + item);
        }
        ids.push_back(static_cast<uint8_t>(id));
    }
    if (ids.empty()) {
        throw std::runtime_error("empty --ids");
    }
    return ids;
}

void usage(const char* prog)
{
    std::cout
        << "Usage: " << prog << " [options]\n"
        << "\n"
        << "Options:\n"
        << "  --dev PATH          Serial device, default /dev/ttyS8\n"
        << "  --baud N            Baud rate, default 38400\n"
        << "  --ids A,B           Motor ids, default 1,2\n"
        << "  --mode torque|current|speed|position  Control mode, default speed\n"
        << "  --m1 VALUE          Target for first id. torque/current=raw, speed=rpm, position=deg\n"
        << "  --m2 VALUE          Target for second id. torque/current=raw, speed=rpm, position=deg\n"
        << "  --accel N           Acceleration byte DATA[6], default 0\n"
        << "  --interval-ms N     Send interval, default 50\n"
        << "  --query-interval-ms N  0x74 position query interval, default 50\n"
        << "  --duration SEC      Run seconds, default 0 means forever\n"
        << "  --no-enable         Do not send enable/mode switch before driving\n"
        << "  --disable-on-exit   Stop output and disable before exit\n"
        << "  --query             Also send 0x74 query frames while running\n"
        << "  --brake             Send speed-mode brake frames instead of target values\n"
        << "  --verbose-tx        Print every TX frame while running\n"
        << "  --dry-run           Print frames without opening the serial port\n"
        << "  -h, --help          Show this help\n"
        << "\n"
        << "Examples:\n"
        << "  " << prog << " --dev /dev/ttyS8 --mode torque --m1 500 --m2 500 --query\n"
        << "  " << prog << " --dev /dev/ttyS8 --mode speed --m1 30 --m2 -30\n"
        << "  " << prog << " --dev /dev/ttyS8 --mode current --m1 2000 --m2 2000\n"
        << "  " << prog << " --dev /dev/ttyS8 --mode position --m1 90 --m2 270\n";
}

struct Options {
    std::string dev = "/dev/ttyS8";
    int baud = 38400;
    std::vector<uint8_t> ids{1, 2};
    std::string mode = "speed";
    double m1 = 0.0;
    double m2 = 0.0;
    int accel = 0;
    int interval_ms = 50;
    int query_interval_ms = 50;
    double duration_sec = 0.0;
    bool enable = true;
    bool disable_on_exit = false;
    bool query = false;
    bool brake = false;
    bool verbose_tx = false;
    bool dry_run = false;
};

Options parse_args(int argc, char* argv[])
{
    Options opt;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need_value = [&](const std::string& name) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error(name + " requires a value");
            }
            return argv[++i];
        };

        if (arg == "--dev") {
            opt.dev = need_value(arg);
        } else if (arg == "--baud") {
            opt.baud = std::stoi(need_value(arg));
        } else if (arg == "--ids") {
            opt.ids = parse_ids(need_value(arg));
        } else if (arg == "--mode") {
            opt.mode = need_value(arg);
        } else if (arg == "--m1") {
            opt.m1 = std::stod(need_value(arg));
        } else if (arg == "--m2") {
            opt.m2 = std::stod(need_value(arg));
        } else if (arg == "--accel") {
            opt.accel = std::stoi(need_value(arg));
        } else if (arg == "--interval-ms") {
            opt.interval_ms = std::stoi(need_value(arg));
        } else if (arg == "--query-interval-ms") {
            opt.query_interval_ms = std::stoi(need_value(arg));
        } else if (arg == "--duration") {
            opt.duration_sec = std::stod(need_value(arg));
        } else if (arg == "--no-enable") {
            opt.enable = false;
        } else if (arg == "--disable-on-exit") {
            opt.disable_on_exit = true;
        } else if (arg == "--query") {
            opt.query = true;
        } else if (arg == "--brake") {
            opt.brake = true;
        } else if (arg == "--verbose-tx") {
            opt.verbose_tx = true;
        } else if (arg == "--dry-run") {
            opt.dry_run = true;
        } else if (arg == "-h" || arg == "--help") {
            usage(argv[0]);
            std::exit(0);
        } else {
            throw std::runtime_error("unknown option: " + arg);
        }
    }

    if (opt.mode != "speed" && opt.mode != "current" &&
        opt.mode != "torque" && opt.mode != "position") {
        throw std::runtime_error("--mode must be torque, current, speed or position");
    }
    if (opt.ids.size() > 2) {
        throw std::runtime_error("this test accepts one or two motor ids");
    }
    if (opt.accel < 0 || opt.accel > 255) {
        throw std::runtime_error("--accel must be 0..255");
    }
    if (opt.interval_ms < 5) {
        throw std::runtime_error("--interval-ms must be >= 5");
    }
    if (opt.query_interval_ms < 5) {
        throw std::runtime_error("--query-interval-ms must be >= 5");
    }

    return opt;
}

uint16_t target_to_protocol(double target, const std::string& mode)
{
    double scaled = target;
    if (mode == "speed") {
        if (target < -380.0 || target > 380.0) {
            throw std::runtime_error("speed target must be -380..380 rpm");
        }
        scaled = target * 10.0;
    } else if (mode == "current" || mode == "torque") {
        if (target < -32767.0 || target > 32767.0) {
            throw std::runtime_error("torque/current target must be raw -32767..32767");
        }
    } else if (mode == "position") {
        if (target < 0.0 || target > 360.0) {
            throw std::runtime_error("position target must be 0..360 deg");
        }
        scaled = target * 32767.0 / 360.0;
    }

    if (scaled >= 0) {
        scaled += 0.5;
    } else {
        scaled -= 0.5;
    }
    return static_cast<uint16_t>(static_cast<int16_t>(scaled));
}

}  // namespace

int main(int argc, char* argv[])
{
    try {
        Options opt = parse_args(argc, argv);
        std::signal(SIGINT, handle_signal);
        std::signal(SIGTERM, handle_signal);

        int fd = -1;
        if (!opt.dry_run) {
            fd = open_serial(opt.dev, opt.baud);
            if (fd < 0) {
                if (errno == EACCES) {
                    std::cerr << "Hint: permission denied. Try running with sudo, or add this user to the serial device group.\n";
                } else if (errno == ENOENT) {
                    std::cerr << "Hint: if sysfs has ttyS8 but /dev/ttyS8 is missing, create/check the device node first.\n";
                }
                return 1;
            }
        }

        std::cout << "motor uart test dev=" << opt.dev
                  << " baud=" << opt.baud
                  << " mode=" << opt.mode
                  << " ids=";
        for (size_t i = 0; i < opt.ids.size(); ++i) {
            if (i) {
                std::cout << ",";
            }
            std::cout << static_cast<int>(opt.ids[i]);
        }
        std::cout << "\n";

        uint8_t mode_code = MODE_SPEED;
        if (opt.mode == "current" || opt.mode == "torque") {
            mode_code = MODE_CURRENT;
        } else if (opt.mode == "position") {
            mode_code = MODE_POSITION;
        }
        if (opt.enable) {
            for (uint8_t id : opt.ids) {
                write_all(fd, make_mode_frame(id, MODE_ENABLE), opt.dry_run, opt.verbose_tx);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                write_all(fd, make_mode_frame(id, mode_code), opt.dry_run, opt.verbose_tx);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }

        std::vector<uint16_t> targets;
        targets.push_back(target_to_protocol(opt.m1, opt.mode));
        if (opt.ids.size() >= 2) {
            targets.push_back(target_to_protocol(opt.m2, opt.mode));
        }

        std::vector<MotorObservation> observations;
        observations.reserve(opt.ids.size());
        for (uint8_t id : opt.ids) {
            observations.push_back(MotorObservation{id});
        }

        std::vector<uint8_t> rx;
        auto start = std::chrono::steady_clock::now();
        auto last_query = start;

        while (g_running) {
            auto now = std::chrono::steady_clock::now();
            if (opt.duration_sec > 0.0) {
                double elapsed = std::chrono::duration<double>(now - start).count();
                if (elapsed >= opt.duration_sec) {
                    break;
                }
            }

            if (!opt.dry_run) {
                poll_rx(fd, rx, opt.ids, observations);
            }

            for (size_t i = 0; i < opt.ids.size(); ++i) {
                uint16_t target = targets[i < targets.size() ? i : 0];
                auto frame = opt.brake
                    ? make_drive_frame(opt.ids[i], 0, 0, true)
                    : make_drive_frame(opt.ids[i], target, static_cast<uint8_t>(opt.accel), false);
                if (!write_all(fd, frame, opt.dry_run, opt.verbose_tx)) {
                    g_running = false;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }

            now = std::chrono::steady_clock::now();
            if (opt.query && now - last_query >= std::chrono::milliseconds(opt.query_interval_ms)) {
                for (uint8_t id : opt.ids) {
                    write_all(fd, make_query_frame(id, CMD_QUERY_OTHER), opt.dry_run, opt.verbose_tx);
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                last_query = now;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(opt.interval_ms));
        }

        if (opt.disable_on_exit) {
            for (uint8_t id : opt.ids) {
                if (opt.mode != "position") {
                    write_all(fd, make_drive_frame(id, 0, 0, false), opt.dry_run, opt.verbose_tx);
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
                write_all(fd, make_mode_frame(id, MODE_DISABLE), opt.dry_run, opt.verbose_tx);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }

        if (fd >= 0) {
            close(fd);
        }
        std::cout << "done\n";
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        usage(argv[0]);
        return 1;
    }

    return 0;
}
