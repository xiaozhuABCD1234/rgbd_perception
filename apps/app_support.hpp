#ifndef APPS_APP_SUPPORT_HPP_
#define APPS_APP_SUPPORT_HPP_

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rgbd/cameras/factory.hpp"
#include "rgbd/core/config.hpp"
#include "rgbd/core/recognizer.hpp"
#include "rgbd/recognition/center_box_recognizer.hpp"
#include "rgbd/recognition/detection_filter.hpp"

#ifdef RGBD_WITH_OPENVINO
#include "rgbd/inference/openvino_engine.hpp"
#include "rgbd/recognition/yolo26_recognizer.hpp"
#endif
#ifdef RGBD_WITH_ONNXRUNTIME
#include "rgbd/inference/onnxruntime_engine.hpp"
#include "rgbd/recognition/yolo26_recognizer.hpp"
#endif

namespace rgbd {
namespace app {

constexpr char kDefaultConfigPath[] = "config/rgbd.yaml";

struct ConfigArgument {
  std::string path = kDefaultConfigPath;
  bool explicit_path = false;
};

inline ConfigArgument ParseConfigArgument(int argc, char** argv) {
  ConfigArgument argument;
  for (int index = 1; index < argc; ++index) {
    const std::string value(argv[index]);
    if (value == "--config") {
      if (index + 1 >= argc) {
        throw std::invalid_argument("--config requires a path");
      }
      argument.path = argv[++index];
      argument.explicit_path = true;
    }
  }
  return argument;
}

inline void LoadConfig(Config& config, const ConfigArgument& argument) {
  if (!argument.explicit_path && !std::filesystem::exists(argument.path)) {
    return;
  }
  config.Load(argument.path);
}

inline float ParseFloat(const std::string& value, const char* name) {
  try {
    std::size_t parsed = 0;
    const float result = std::stof(value, &parsed);
    if (parsed != value.size()) {
      throw std::invalid_argument(std::string(name) + " must be a number");
    }
    return result;
  } catch (const std::invalid_argument&) {
    throw std::invalid_argument(std::string(name) + " must be a number");
  } catch (const std::out_of_range&) {
    throw std::invalid_argument(std::string(name) + " is out of range");
  }
}

inline int ParsePositiveInt(const std::string& value, const char* name) {
  try {
    std::size_t parsed = 0;
    const int result = std::stoi(value, &parsed);
    if (parsed != value.size() || result <= 0) {
      throw std::invalid_argument(std::string(name) + " must be positive");
    }
    return result;
  } catch (const std::invalid_argument&) {
    throw std::invalid_argument(std::string(name) + " must be positive");
  } catch (const std::out_of_range&) {
    throw std::invalid_argument(std::string(name) + " is out of range");
  }
}

inline std::vector<std::string> LoadLabels(const std::string& path) {
  if (path.empty()) {
    return {};
  }
  std::ifstream stream(path);
  if (!stream) {
    throw std::invalid_argument("failed to open labels file: " + path);
  }
  std::vector<std::string> labels;
  std::string line;
  while (std::getline(stream, line)) {
    if (!line.empty()) {
      labels.push_back(line);
    }
  }
  return labels;
}

struct RecognizerOptions {
  std::string model_path;
  std::string labels_path;
  std::string device = "CPU";
  std::string fallback_label = "object";
  int input_size = 640;
  float confidence = 0.25F;
  float iou = 0.45F;
  bool enable_filter = true;
  DetectionFilterConfig filter;
};

inline std::unique_ptr<IVisionRecognizer> CreateRecognizer(
    const RecognizerOptions& options) {
  if (options.model_path.empty()) {
    return std::make_unique<CenterBoxRecognizer>(
        CenterBoxRecognizerConfig{options.fallback_label, 0.5F, 1.0F});
  }
#if defined(RGBD_WITH_OPENVINO) || defined(RGBD_WITH_ONNXRUNTIME)
  std::shared_ptr<IInferenceEngine> engine;
#if defined(RGBD_WITH_ONNXRUNTIME)
  bool use_coreml = options.device == "COREML";
#if defined(__APPLE__)
  use_coreml =
      use_coreml || options.device == "GPU" || options.device == "AUTO";
#endif
  if (use_coreml) {
    engine = std::make_shared<OnnxRuntimeEngine>(OnnxRuntimeConfig{"COREML"});
  } else
#endif
#if defined(RGBD_WITH_OPENVINO)
  {
    engine = std::make_shared<OpenVinoEngine>(OpenVinoConfig{options.device});
  }
#elif defined(RGBD_WITH_ONNXRUNTIME)
  {
    engine =
        std::make_shared<OnnxRuntimeEngine>(OnnxRuntimeConfig{options.device});
  }
#endif
  engine->Load(options.model_path);
  Yolo26Config config;
  config.labels = LoadLabels(options.labels_path);
  config.input_width = options.input_size;
  config.input_height = options.input_size;
  config.confidence_threshold = options.confidence;
  config.iou_threshold = options.iou;
  auto recognizer = std::make_unique<Yolo26Recognizer>(engine, config);
  if (!options.enable_filter) {
    return recognizer;
  }
  return std::make_unique<FilteringRecognizer>(std::move(recognizer),
                                               options.filter);
#else
  throw std::runtime_error(
      "model inference requires an enabled OpenVINO or ONNX Runtime backend");
#endif
}

struct CameraOptions {
  CameraConfig camera;
  int timeout_ms = 1000;
};

inline int LoadPositiveInt(const Config& config, const std::string& path,
                           int fallback) {
  const int value = config.GetInt(path, fallback);
  if (value <= 0) {
    throw std::invalid_argument(path + " must be positive");
  }
  return value;
}

inline CameraOptions LoadCameraOptions(const Config& config) {
  CameraOptions options;
  CameraConfig& camera = options.camera;
  camera.backend = config.GetString("camera.backend", camera.backend);
  camera.id = config.GetString("camera.id", camera.id);
  camera.serial = config.GetString("camera.serial", camera.serial);
  camera.depth.width = static_cast<std::size_t>(LoadPositiveInt(
      config, "camera.depth.width", static_cast<int>(camera.depth.width)));
  camera.depth.height = static_cast<std::size_t>(LoadPositiveInt(
      config, "camera.depth.height", static_cast<int>(camera.depth.height)));
  camera.depth.fps =
      LoadPositiveInt(config, "camera.depth.fps", camera.depth.fps);
  camera.depth.format =
      config.GetString("camera.depth.format", camera.depth.format);
  camera.depth_control.auto_exposure = config.GetBool(
      "camera.depth.auto_exposure", camera.depth_control.auto_exposure);
  camera.depth_control.exposure_us = LoadPositiveInt(
      config, "camera.depth.exposure_us", camera.depth_control.exposure_us);
  camera.depth_control.gain =
      LoadPositiveInt(config, "camera.depth.gain", camera.depth_control.gain);
  camera.depth_control.disparity_search_range =
      LoadPositiveInt(config, "camera.depth.disparity_search_range",
                      camera.depth_control.disparity_search_range);
  camera.depth_control.ae_max_exposure_us =
      LoadPositiveInt(config, "camera.depth.ae_max_exposure_us",
                      camera.depth_control.ae_max_exposure_us);
  camera.depth_control.min_depth_m = config.GetFloat(
      "camera.depth.min_depth_m", camera.depth_control.min_depth_m);
  camera.depth_control.max_depth_m = config.GetFloat(
      "camera.depth.max_depth_m", camera.depth_control.max_depth_m);
  if (camera.depth_control.min_depth_m <= 0.0F ||
      camera.depth_control.max_depth_m <= camera.depth_control.min_depth_m) {
    throw std::invalid_argument("camera depth range is invalid");
  }
  camera.color.width = static_cast<std::size_t>(LoadPositiveInt(
      config, "camera.color.width", static_cast<int>(camera.color.width)));
  camera.color.height = static_cast<std::size_t>(LoadPositiveInt(
      config, "camera.color.height", static_cast<int>(camera.color.height)));
  camera.color.fps =
      LoadPositiveInt(config, "camera.color.fps", camera.color.fps);
  camera.color.format =
      config.GetString("camera.color.format", camera.color.format);
  camera.align_depth_to_color = config.GetBool("camera.align_depth_to_color",
                                               camera.align_depth_to_color);
  camera.source = config.GetString("camera.source", camera.source);
  camera.loop = config.GetBool("camera.loop", camera.loop);
  camera.depth_m = config.GetFloat("camera.depth_m", camera.depth_m);
  options.timeout_ms =
      LoadPositiveInt(config, "camera.timeout_ms", options.timeout_ms);
  if (camera.backend.empty()) {
    throw std::invalid_argument("camera.backend must not be empty");
  }
  if (camera.id.empty()) {
    throw std::invalid_argument("camera.id must not be empty");
  }
  return options;
}

inline std::string FormatMetres(float value) {
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(3) << value;
  return stream.str();
}

inline std::string DescribeCamera(const CameraConfig& camera) {
  return camera.backend + " depth=" + std::to_string(camera.depth.width) + "x" +
         std::to_string(camera.depth.height) + "@" +
         std::to_string(camera.depth.fps) + "fps/" + camera.depth.format +
         " color=" + std::to_string(camera.color.width) + "x" +
         std::to_string(camera.color.height) + "@" +
         std::to_string(camera.color.fps) + "fps/" + camera.color.format +
         " align=" + (camera.align_depth_to_color ? "true" : "false") +
         " exposure=" +
         (camera.depth_control.auto_exposure
              ? "auto"
              : std::to_string(camera.depth_control.exposure_us) + "us") +
         " gain=" + std::to_string(camera.depth_control.gain) + " disparity=" +
         std::to_string(camera.depth_control.disparity_search_range) +
         " range=" + FormatMetres(camera.depth_control.min_depth_m) + "-" +
         FormatMetres(camera.depth_control.max_depth_m) + "m";
}

}  // namespace app
}  // namespace rgbd

#endif
