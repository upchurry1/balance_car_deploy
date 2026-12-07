#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace balance::wire {

inline std::uint8_t crc8_maxim(const std::uint8_t* data, std::size_t size)
{
    std::uint8_t crc = 0;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
    }
    return crc;
}

inline bool jy901_checksum(const std::uint8_t* frame)
{
    std::uint8_t sum = 0;
    for (int i = 0; i < 10; ++i) sum += frame[i];
    return sum == frame[10];
}

inline std::int16_t signed16(std::uint8_t high, std::uint8_t low)
{
    const int raw = (static_cast<int>(high) << 8) | low;
    return static_cast<std::int16_t>(raw <= 32767 ? raw : raw - 65536);
}

using MotorFrame = std::array<std::uint8_t, 10>;

inline MotorFrame motor_frame(int id, std::uint8_t cmd, std::uint16_t data)
{
    MotorFrame frame{static_cast<std::uint8_t>(id), cmd, static_cast<std::uint8_t>(data >> 8),
                     static_cast<std::uint8_t>(data)};
    frame[9] = crc8_maxim(frame.data(), 9);
    return frame;
}

}  // namespace balance::wire
