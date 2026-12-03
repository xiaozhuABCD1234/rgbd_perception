#include "rgbd/inference/onnxruntime_engine.hpp"

#include <onnxruntime_cxx_api.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace rgbd {

class OnnxRuntimeEngine::Impl {
 public:
  explicit Impl(OnnxRuntimeConfig engine_config)
      : config(std::move(engine_config)),
        env(ORT_LOGGING_LEVEL_WARNING, "rgbd_perception") {
    if (config.device != "CPU" && config.device != "COREML") {
      throw std::invalid_argument("ONNX Runtime device must be CPU or COREML");
    }
  }

  void Load(const std::string& model_path) {
    if (model_path.empty()) {
      throw std::invalid_argument("ONNX Runtime model path must not be empty");
    }
    Ort::SessionOptions options;
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    if (config.device == "COREML") {
#if defined(__APPLE__)
      options.AppendExecutionProvider(
          "CoreML", {{"MLComputeUnits", "ALL"}, {"ModelFormat", "MLProgram"}});
#else
      throw std::invalid_argument(
          "COREML execution is only available on macOS");
#endif
    }
    session = std::make_unique<Ort::Session>(env, model_path.c_str(), options);
  }

  [[nodiscard]] TensorMap Infer(const TensorMap& inputs) {
    if (session == nullptr) {
      throw std::logic_error("ONNX Runtime model is not loaded");
    }

    Ort::AllocatorWithDefaultOptions allocator;
    std::vector<Ort::AllocatedStringPtr> input_name_storage;
    std::vector<const char*> input_names;
    std::vector<std::vector<float>> input_values;
    std::vector<Ort::Value> input_tensors;
    const Ort::MemoryInfo memory_info =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const std::size_t input_count = session->GetInputCount();
    input_name_storage.reserve(input_count);
    input_names.reserve(input_count);
    input_values.reserve(input_count);
    input_tensors.reserve(input_count);

    for (std::size_t index = 0; index < input_count; ++index) {
      input_name_storage.push_back(
          session->GetInputNameAllocated(index, allocator));
      const char* input_name = input_name_storage.back().get();
      const auto found = inputs.find(input_name);
      const Tensor* tensor = nullptr;
      if (found != inputs.end()) {
        tensor = &found->second;
      } else if (inputs.size() == 1 && input_count == 1) {
        tensor = &inputs.begin()->second;
      } else {
        throw std::invalid_argument("missing ONNX Runtime input: " +
                                    std::string(input_name));
      }
      if (tensor->DataType() != TensorDataType::kFloat32) {
        throw std::invalid_argument("ONNX Runtime input must be float32");
      }
      input_values.push_back(tensor->AsFloat32());
      const auto& shape = tensor->Shape();
      input_tensors.push_back(Ort::Value::CreateTensor<float>(
          memory_info, input_values.back().data(), input_values.back().size(),
          shape.data(), shape.size()));
      input_names.push_back(input_name);
    }

    std::vector<Ort::AllocatedStringPtr> output_name_storage;
    std::vector<const char*> output_names;
    const std::size_t output_count = session->GetOutputCount();
    output_name_storage.reserve(output_count);
    output_names.reserve(output_count);
    for (std::size_t index = 0; index < output_count; ++index) {
      output_name_storage.push_back(
          session->GetOutputNameAllocated(index, allocator));
      output_names.push_back(output_name_storage.back().get());
    }

    std::vector<Ort::Value> values = session->Run(
        Ort::RunOptions{nullptr}, input_names.data(), input_tensors.data(),
        input_tensors.size(), output_names.data(), output_names.size());
    TensorMap outputs;
    for (std::size_t index = 0; index < values.size(); ++index) {
      if (!values[index].IsTensor()) {
        throw std::runtime_error("ONNX Runtime output is not a tensor");
      }
      const Ort::TensorTypeAndShapeInfo info =
          values[index].GetTensorTypeAndShapeInfo();
      if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
        throw std::runtime_error("ONNX Runtime output is not float32");
      }
      const std::vector<std::int64_t> shape = info.GetShape();
      const std::size_t count = info.GetElementCount();
      const float* data = values[index].GetTensorData<float>();
      outputs.emplace(
          output_names[index],
          Tensor::Float32(shape, std::vector<float>(data, data + count)));
    }
    return outputs;
  }

  [[nodiscard]] std::string Name() const {
    return "onnxruntime:" + config.device;
  }

  OnnxRuntimeConfig config;
  Ort::Env env;
  std::unique_ptr<Ort::Session> session;
};

OnnxRuntimeEngine::OnnxRuntimeEngine(OnnxRuntimeConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

OnnxRuntimeEngine::~OnnxRuntimeEngine() = default;

void OnnxRuntimeEngine::Load(const std::string& model_path) {
  impl_->Load(model_path);
}

TensorMap OnnxRuntimeEngine::Infer(const TensorMap& inputs) {
  return impl_->Infer(inputs);
}

std::string OnnxRuntimeEngine::Name() const { return impl_->Name(); }

}  // namespace rgbd
