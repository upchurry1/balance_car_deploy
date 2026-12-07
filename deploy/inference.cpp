#include "inference.hpp"

#include <stdexcept>
#include <vector>

namespace balance {

Inference::Inference(const std::filesystem::path& model)
{
    Ort::SessionOptions options;
    options.SetExecutionMode(ORT_SEQUENTIAL);
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    options.AddConfigEntry("session.intra_op.allow_spinning", "0");
    options.AddConfigEntry("session.inter_op.allow_spinning", "0");
    session_ = Ort::Session(env_, model.c_str(), options);
    if (session_.GetInputCount() != 1 || session_.GetOutputCount() != 1)
        throw std::runtime_error("ONNX must have exactly one input and one output");

    const auto in_type = session_.GetInputTypeInfo(0);
    const auto out_type = session_.GetOutputTypeInfo(0);
    const std::array<int64_t, 2> input_shape{1, static_cast<int64_t>(input_.size())};
    const std::array<int64_t, 2> output_shape{1, static_cast<int64_t>(output_.size())};
    auto check = [](const Ort::TypeInfo& type, const auto& shape, const char* message) {
        if (type.GetONNXType() != ONNX_TYPE_TENSOR) throw std::runtime_error(message);
        const auto tensor = type.GetTensorTypeAndShapeInfo();
        if (tensor.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            tensor.GetShape() != std::vector<int64_t>(shape.begin(), shape.end())) throw std::runtime_error(message);
    };
    check(in_type, input_shape, "ONNX input must be float32[1,52]");
    check(out_type, output_shape, "ONNX output must be float32[1,2]");
    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_.GetInputNameAllocated(0, allocator).get();
    output_name_ = session_.GetOutputNameAllocated(0, allocator).get();
    in_ = Ort::Value::CreateTensor<float>(memory_, input_.data(), input_.size(), input_shape.data(), input_shape.size());
    out_ = Ort::Value::CreateTensor<float>(memory_, output_.data(), output_.size(), output_shape.data(), output_shape.size());
}

Vec2 Inference::run(const Observation& observation)
{
    input_ = observation;
    const char* in_name = input_name_.c_str();
    const char* out_name = output_name_.c_str();
    session_.Run(run_options_, &in_name, &in_, 1, &out_name, &out_, 1);
    return output_;
}

}  // namespace balance
