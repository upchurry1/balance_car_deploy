#pragma once

#include "core.hpp"

#include <csignal>
#include <vector>

namespace balance {

int probe_imu(const ImuConfig& cfg, int samples);
int probe_motor(const MotorBusConfig& cfg, const std::vector<int>& ids);
int bench_zero_motors(const Config& cfg, const volatile std::sig_atomic_t& interrupted);

}  // namespace balance
