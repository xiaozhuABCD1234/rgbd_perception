#ifndef RGBD_INFERENCE_ONNXRUNTIME_ENGINE_HPP_
#define RGBD_INFERENCE_ONNXRUNTIME_ENGINE_HPP_

#include <memory>
#include <string>

#include "rgbd/inference/engine.hpp"

namespace rgbd {

struct OnnxRuntimeConfig {
  // Supported values: CPU and COREML (macOS only).
  std::string device = "CPU";
};

class OnnxRuntimeEngine final : public IInferenceEngine {
 public:
  explicit OnnxRuntimeEngine(OnnxRuntimeConfig config = {});
  ~OnnxRuntimeEngine() override;

  OnnxRuntimeEngine(const OnnxRuntimeEngine&) = delete;
  OnnxRuntimeEngine& operator=(const OnnxRuntimeEngine&) = delete;

  void Load(const std::string& model_path) override;
  [[nodiscard]] TensorMap Infer(const TensorMap& inputs) override;
  [[nodiscard]] std::string Name() const override;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rgbd

#endif
