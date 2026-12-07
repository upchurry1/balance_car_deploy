#include <iostream>
#include <iomanip>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <string>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <vector>
#include <stdexcept>

#include "../deploy/wire.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMagDeclinationDeg = 0.0;

// Fill these after a local hard-iron/soft-iron calibration if absolute yaw matters.
constexpr double kMagOffsetX = 0.0;
constexpr double kMagOffsetY = 0.0;
constexpr double kMagOffsetZ = 0.0;
constexpr double kMagScaleX = 1.0;
constexpr double kMagScaleY = 1.0;
constexpr double kMagScaleZ = 1.0;

struct ImuState {
    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    bool has_angle = false;
};

struct Options {
    std::string dev = "/dev/ttyS3";
    int baud = 230400;
    bool enable_mag_output = false;
    bool mag_cal_start = false;
    bool mag_cal_save = false;
    bool zero_yaw = false;
};

} // namespace

static void usage(const char* prog)
{
    std::cout
        << "Usage: " << prog << " [dev] [baud] [options]\n"
        << "\n"
        << "Options:\n"
        << "  --dev PATH             Serial device, default /dev/ttyS3\n"
        << "  --baud N               Baud rate, default 230400\n"
        << "  --enable-mag-output    Enable 0x54 magnetometer output on the IMU\n"
        << "  --mag-cal-start        Start magnetometer calibration mode\n"
        << "  --mag-cal-save         Save/end magnetometer calibration\n"
        << "  --zero-yaw             Set current heading angle to zero\n"
        << "  -h, --help             Show this help\n";
}

static Options parse_options(int argc, char* argv[])
{
    Options opt;
    int positional = 0;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "-h" || arg == "--help") {
            usage(argv[0]);
            std::exit(0);
        } else if (arg == "--dev") {
            if (++i >= argc) throw std::runtime_error("--dev requires PATH");
            opt.dev = argv[i];
        } else if (arg == "--baud") {
            if (++i >= argc) throw std::runtime_error("--baud requires N");
            opt.baud = std::stoi(argv[i]);
        } else if (arg == "--enable-mag-output") {
            opt.enable_mag_output = true;
        } else if (arg == "--mag-cal-start") {
            opt.mag_cal_start = true;
        } else if (arg == "--mag-cal-save") {
            opt.mag_cal_save = true;
        } else if (arg == "--zero-yaw") {
            opt.zero_yaw = true;
        } else if (!arg.empty() && arg[0] == '-') {
            throw std::runtime_error("unknown option: " + arg);
        } else if (positional == 0) {
            opt.dev = arg;
            ++positional;
        } else if (positional == 1) {
            opt.baud = std::stoi(arg);
            ++positional;
        } else {
            throw std::runtime_error("too many positional arguments");
        }
    }

    return opt;
}

static speed_t baud_to_flag(int baud)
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
            throw std::runtime_error("Unsupported baud rate");
    }
}

static int open_serial(const char* dev, int baud)
{
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        perror("open serial failed");
        return -1;
    }

    termios tty{};
    if (tcgetattr(fd, &tty) != 0) {
        perror("tcgetattr failed");
        close(fd);
        return -1;
    }

    cfmakeraw(&tty);

    speed_t speed = baud_to_flag(baud);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);

    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~PARENB;     // 无校验
    tty.c_cflag &= ~CSTOPB;     // 1 位停止位
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;         // 8 位数据位

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;        // 0.1 s 超时

    tcflush(fd, TCIFLUSH);

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("tcsetattr failed");
        close(fd);
        return -1;
    }

    return fd;
}

static bool write_all(int fd, const uint8_t* data, size_t len)
{
    size_t written = 0;
    while (written < len) {
        ssize_t n = write(fd, data + written, len - written);
        if (n < 0) {
            perror("write failed");
            return false;
        }
        written += static_cast<size_t>(n);
    }
    tcdrain(fd);
    return true;
}

static bool write_reg(int fd, uint8_t reg, uint16_t value)
{
    uint8_t cmd[5] = {
        0xff,
        0xaa,
        reg,
        static_cast<uint8_t>(value & 0xff),
        static_cast<uint8_t>((value >> 8) & 0xff),
    };
    return write_all(fd, cmd, sizeof(cmd));
}

static bool unlock_config(int fd)
{
    const uint8_t cmd[5] = {0xff, 0xaa, 0x69, 0x88, 0xb5};
    return write_all(fd, cmd, sizeof(cmd));
}

static bool save_config(int fd)
{
    return write_reg(fd, 0x00, 0x0000);
}

static bool configure_imu(int fd, const Options& opt)
{
    if (!opt.enable_mag_output && !opt.mag_cal_start && !opt.mag_cal_save && !opt.zero_yaw) {
        return true;
    }

    if (!unlock_config(fd)) return false;
    usleep(100000);

    if (opt.enable_mag_output) {
        // RSW bit mask: ACC(0x51), GYRO(0x52), ANGLE(0x53), MAG(0x54).
        if (!write_reg(fd, 0x02, 0x001e)) return false;
        usleep(100000);
        std::cout << "Configured output content: ACC/GYRO/ANGLE/MAG" << std::endl;
    }

    if (opt.mag_cal_start) {
        if (!write_reg(fd, 0x01, 0x0007)) return false;
        usleep(100000);
        std::cout << "Started magnetometer calibration; rotate the IMU around all axes." << std::endl;
    }

    if (opt.zero_yaw) {
        if (!write_reg(fd, 0x01, 0x0004)) return false;
        usleep(100000);
        std::cout << "Set current heading angle to zero." << std::endl;
    }

    if (opt.enable_mag_output || opt.mag_cal_save || opt.zero_yaw) {
        if (!save_config(fd)) return false;
        usleep(100000);
        std::cout << "Saved IMU configuration." << std::endl;
    }

    return true;
}

static int16_t to_int16(uint8_t low, uint8_t high)
{
    return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
}

static bool check_sum(const uint8_t frame[11])
{
    return balance::wire::jy901_checksum(frame);
}

static bool is_known_frame_type(uint8_t type)
{
    return type == 0x51 || type == 0x52 || type == 0x53 || type == 0x54;
}

static double deg_to_rad(double deg)
{
    return deg * kPi / 180.0;
}

static double normalize_deg(double deg)
{
    while (deg >= 180.0) deg -= 360.0;
    while (deg < -180.0) deg += 360.0;
    return deg;
}

static double mag_yaw_deg(int16_t raw_mx, int16_t raw_my, int16_t raw_mz,
                          double roll_deg, double pitch_deg)
{
    double mx = (raw_mx - kMagOffsetX) * kMagScaleX;
    double my = (raw_my - kMagOffsetY) * kMagScaleY;
    double mz = (raw_mz - kMagOffsetZ) * kMagScaleZ;

    double roll = deg_to_rad(roll_deg);
    double pitch = deg_to_rad(pitch_deg);

    double cos_roll = std::cos(roll);
    double sin_roll = std::sin(roll);
    double cos_pitch = std::cos(pitch);
    double sin_pitch = std::sin(pitch);

    double xh = mx * cos_pitch + mz * sin_pitch;
    double yh = mx * sin_roll * sin_pitch + my * cos_roll - mz * sin_roll * cos_pitch;

    double yaw = std::atan2(yh, xh) * 180.0 / kPi + kMagDeclinationDeg;
    return normalize_deg(yaw);
}

static bool parse_frame(const uint8_t frame[11], ImuState& state)
{
    if (frame[0] != 0x55) return false;
    if (!is_known_frame_type(frame[1])) return false;
    if (!check_sum(frame)) return false;

    uint8_t type = frame[1];

    int16_t x = to_int16(frame[2], frame[3]);
    int16_t y = to_int16(frame[4], frame[5]);
    int16_t z = to_int16(frame[6], frame[7]);

    switch (type) {
        case 0x51: {
            double ax = x / 32768.0 * 16.0;
            double ay = y / 32768.0 * 16.0;
            double az = z / 32768.0 * 16.0;

            std::cout << std::fixed << std::setprecision(3)
                      << "[ACC]  "
                      << "ax=" << ax << " g, "
                      << "ay=" << ay << " g, "
                      << "az=" << az << " g"
                      << std::endl;
            break;
        }

        case 0x52: {
            double gx = x / 32768.0 * 2000.0;
            double gy = y / 32768.0 * 2000.0;
            double gz = z / 32768.0 * 2000.0;

            std::cout << std::fixed << std::setprecision(3)
                      << "[GYRO] "
                      << "gx=" << gx << " deg/s, "
                      << "gy=" << gy << " deg/s, "
                      << "gz=" << gz << " deg/s"
                      << std::endl;
            break;
        }

        case 0x53: {
            double roll  = x / 32768.0 * 180.0;
            double pitch = y / 32768.0 * 180.0;
            double yaw   = z / 32768.0 * 180.0;

            state.roll_deg = roll;
            state.pitch_deg = pitch;
            state.has_angle = true;

            std::cout << std::fixed << std::setprecision(3)
                      << "[ANGLE] "
                      << "roll=" << roll << " deg, "
                      << "pitch=" << pitch << " deg, "
                      << "yaw=" << yaw << " deg"
                      << std::endl;
            break;
        }

        case 0x54: {
            double yaw_mag = mag_yaw_deg(x, y, z, state.roll_deg, state.pitch_deg);

            std::cout << "[MAG]  "
                      << "mx=" << x << ", "
                      << "my=" << y << ", "
                      << "mz=" << z
                      << std::endl;
            std::cout << std::fixed << std::setprecision(3)
                      << "[MAG_YAW] "
                      << "yaw=" << yaw_mag << " deg, "
                      << "tilt_comp=" << (state.has_angle ? "yes" : "no")
                      << std::endl;
            break;
        }

        default:
            break;
    }

    return true;
}

int main(int argc, char* argv[])
{
    Options opt;
    try {
        opt = parse_options(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        usage(argv[0]);
        return 1;
    }

    int fd = open_serial(opt.dev.c_str(), opt.baud);
    if (fd < 0) {
        return 1;
    }

    std::cout << "Open " << opt.dev << " success, baud = " << opt.baud << std::endl;
    if (!configure_imu(fd, opt)) {
        close(fd);
        return 1;
    }
    std::cout << "Press Ctrl+C to stop." << std::endl;

    std::vector<uint8_t> buffer;
    buffer.reserve(64);
    ImuState state;

    while (true) {
        uint8_t byte;
        int n = read(fd, &byte, 1);

        if (n > 0) {
            buffer.push_back(byte);

            while (!buffer.empty() && buffer.front() != 0x55) {
                buffer.erase(buffer.begin());
            }

            while (buffer.size() >= 11) {
                uint8_t frame[11];
                std::memcpy(frame, buffer.data(), 11);

                if (parse_frame(frame, state)) {
                    buffer.erase(buffer.begin(), buffer.begin() + 11);
                } else {
                    buffer.erase(buffer.begin());
                }
            }
        } else {
            usleep(1000);
        }
    }

    close(fd);
    return 0;
}
