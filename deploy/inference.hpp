#pragma once

#include "core.hpp"

#include <onnxruntime_cxx_api.h>

namespace balance {

class Inference {
public:
    explicit Inference(const std::filesystem::path& model);
    Vec2 run(const Observation& observation);
private:
    Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "balance_car"};
    Ort::Session session_{nullptr};
    Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Observation input_{};
    Vec2 output_{};
    Ort::Value in_{nullptr}, out_{nullptr};
    std::string input_name_, output_name_;
    Ort::RunOptions run_options_;
};

}  // namespace balance
