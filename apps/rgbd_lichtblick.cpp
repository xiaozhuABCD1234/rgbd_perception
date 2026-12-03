#include <chrono>
#include <cerrno>
#include <csignal>
#include <cstddef>
#include <exception>
#include <fcntl.h>
#include <memory>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <vector>

#include "app_support.hpp"
#include "rgbd/cameras/factory.hpp"
#include "rgbd/core/config.hpp"
#include "rgbd/core/depth_estimator.hpp"
#include "rgbd/core/logging.hpp"
#include "rgbd/core/object_geometry.hpp"
#include "rgbd/core/perception_pipeline.hpp"
#include "rgbd/io/frame_dataset_writer.hpp"
#include "rgbd/io/lichtblick_server.hpp"
#include "rgbd/io/local_web_server.hpp"
#include "rgbd/io/mcap_image_writer.hpp"
#include "rgbd/version.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void HandleSignal(int) { g_stop = 1; }

class TerminalSpaceReader {
 public:
  TerminalSpaceReader() {
    if (!isatty(STDIN_FILENO)) {
      throw std::runtime_error(
          "manual dataset capture requires an interactive terminal");
    }
    if (tcgetattr(STDIN_FILENO, &original_terminal_) != 0) {
      throw std::runtime_error("failed to read terminal settings");
    }
    original_flags_ = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (original_flags_ < 0) {
      throw std::runtime_error("failed to read terminal input flags");
    }

    termios capture_terminal = original_terminal_;
    capture_terminal.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    capture_terminal.c_cc[VMIN] = 0;
    capture_terminal.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSAFLUSH, &capture_terminal) != 0) {
      throw std::runtime_error("failed to enable single-key terminal input");
    }
    if (fcntl(STDIN_FILENO, F_SETFL, original_flags_ | O_NONBLOCK) < 0) {
      (void)tcsetattr(STDIN_FILENO, TCSAFLUSH, &original_terminal_);
      throw std::runtime_error("failed to enable non-blocking terminal input");
    }
    active_ = true;
  }

  ~TerminalSpaceReader() { Restore(); }

  TerminalSpaceReader(const TerminalSpaceReader&) = delete;
  TerminalSpaceReader& operator=(const TerminalSpaceReader&) = delete;

  [[nodiscard]] bool SpacePressed() const {
    bool pressed = false;
    char key = '\0';
    while (true) {
      const ssize_t count = read(STDIN_FILENO, &key, 1);
      if (count == 1) {
        pressed = pressed || key == ' ';
        continue;
      }
      if (count < 0 && errno == EINTR) {
        continue;
      }
      if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        throw std::runtime_error("failed to read terminal key");
      }
      break;
    }
    return pressed;
  }

 private:
  void Restore() noexcept {
    if (!active_) {
      return;
    }
    (void)tcsetattr(STDIN_FILENO, TCSAFLUSH, &original_terminal_);
    (void)fcntl(STDIN_FILENO, F_SETFL, original_flags_);
    active_ = false;
  }

  termios original_terminal_{};
  int original_flags_ = -1;
  bool active_ = false;
};

struct Options {
  rgbd::CameraConfig camera;
  std::string camera_uri;
  std::string output;
  std::string sensor_mcap_path;
  std::string perception_mcap_path;
  std::string capture_directory;
  std::string model_path;
  std::string labels_path;
  std::string device = "CPU";
  int input_size = 640;
  float confidence = 0.25F;
  float iou = 0.45F;
  bool filter = true;
  int cluster_stride = 2;
  float cluster_voxel_m = 0.025F;
  int min_cluster_points = 20;
  int frames = 0;
  int port = 8765;
  int http_port = 8080;
  std::string web_root = "data/lichtblick-web";
  int timeout_ms = 1000;
};

Options LoadOptions(const rgbd::Config& config) {
  Options options;
  const rgbd::app::CameraOptions camera = rgbd::app::LoadCameraOptions(config);
  options.camera = camera.camera;
  options.timeout_ms = camera.timeout_ms;
  return options;
}

Options ParseOptions(int argc, char** argv, Options options) {
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument == "--") {
      continue;
    }
    if (argument == "--config") {
      ++index;
      continue;
    }
    if (argument == "--camera") {
      if (++index >= argc) {
        throw std::invalid_argument("--camera requires a value");
      }
      options.camera_uri = argv[index];
    } else if (argument == "--output") {
      if (++index >= argc) {
        throw std::invalid_argument("--output requires a path");
      }
      options.output = argv[index];
    } else if (argument == "--record-sensors") {
      if (++index >= argc) {
        throw std::invalid_argument("--record-sensors requires a path");
      }
      options.sensor_mcap_path = argv[index];
    } else if (argument == "--record-perception") {
      if (++index >= argc) {
        throw std::invalid_argument("--record-perception requires a path");
      }
      options.perception_mcap_path = argv[index];
    } else if (argument == "--capture-dir") {
      if (++index >= argc) {
        throw std::invalid_argument("--capture-dir requires a directory");
      }
      options.capture_directory = argv[index];
    } else if (argument == "--model") {
      if (++index >= argc) {
        throw std::invalid_argument("--model requires a path");
      }
      options.model_path = argv[index];
    } else if (argument == "--labels") {
      if (++index >= argc) {
        throw std::invalid_argument("--labels requires a path");
      }
      options.labels_path = argv[index];
    } else if (argument == "--device") {
      if (++index >= argc) {
        throw std::invalid_argument("--device requires a value");
      }
      options.device = argv[index];
    } else if (argument == "--imgsz") {
      if (++index >= argc) {
        throw std::invalid_argument("--imgsz requires a value");
      }
      options.input_size = rgbd::app::ParsePositiveInt(argv[index], "--imgsz");
    } else if (argument == "--confidence") {
      if (++index >= argc) {
        throw std::invalid_argument("--confidence requires a value");
      }
      options.confidence = rgbd::app::ParseFloat(argv[index], "--confidence");
      if (options.confidence < 0.0F || options.confidence > 1.0F) {
        throw std::invalid_argument("--confidence must be in [0, 1]");
      }
    } else if (argument == "--iou") {
      if (++index >= argc) {
        throw std::invalid_argument("--iou requires a value");
      }
      options.iou = rgbd::app::ParseFloat(argv[index], "--iou");
      if (options.iou < 0.0F || options.iou > 1.0F) {
        throw std::invalid_argument("--iou must be in [0, 1]");
      }
    } else if (argument == "--no-filter") {
      options.filter = false;
    } else if (argument == "--cluster-stride") {
      if (++index >= argc) {
        throw std::invalid_argument("--cluster-stride requires a value");
      }
      options.cluster_stride =
          rgbd::app::ParsePositiveInt(argv[index], "--cluster-stride");
    } else if (argument == "--cluster-voxel") {
      if (++index >= argc) {
        throw std::invalid_argument("--cluster-voxel requires a value");
      }
      options.cluster_voxel_m =
          rgbd::app::ParseFloat(argv[index], "--cluster-voxel");
      if (options.cluster_voxel_m <= 0.0F) {
        throw std::invalid_argument("--cluster-voxel must be positive");
      }
    } else if (argument == "--min-cluster-points") {
      if (++index >= argc) {
        throw std::invalid_argument("--min-cluster-points requires a value");
      }
      options.min_cluster_points =
          rgbd::app::ParsePositiveInt(argv[index], "--min-cluster-points");
    } else if (argument == "--frames") {
      if (++index >= argc) {
        throw std::invalid_argument("--frames requires a value");
      }
      options.frames = rgbd::app::ParsePositiveInt(argv[index], "--frames");
    } else if (argument == "--port") {
      if (++index >= argc) {
        throw std::invalid_argument("--port requires a value");
      }
      options.port = rgbd::app::ParsePositiveInt(argv[index], "--port");
    } else if (argument == "--http-port") {
      if (++index >= argc) {
        throw std::invalid_argument("--http-port requires a value");
      }
      options.http_port =
          rgbd::app::ParsePositiveInt(argv[index], "--http-port");
    } else if (argument == "--web-root") {
      if (++index >= argc) {
        throw std::invalid_argument("--web-root requires a path");
      }
      options.web_root = argv[index];
    } else {
      throw std::invalid_argument("unknown argument: " + argument);
    }
  }
  if (!options.output.empty() && (!options.sensor_mcap_path.empty() ||
                                  !options.perception_mcap_path.empty())) {
    throw std::invalid_argument(
        "--output cannot be combined with split MCAP recording options");
  }
  if (!options.sensor_mcap_path.empty() &&
      options.sensor_mcap_path == options.perception_mcap_path) {
    throw std::invalid_argument(
        "sensor and perception MCAP files must have different paths");
  }
  if (!options.capture_directory.empty() &&
      (!options.output.empty() || !options.sensor_mcap_path.empty() ||
       !options.perception_mcap_path.empty())) {
    throw std::invalid_argument(
        "manual dataset capture cannot be combined with automatic MCAP "
        "recording");
  }
  return options;
}

struct InferenceState {
  explicit InferenceState(const Options& options)
      : recognizer(CreateRecognizer(options)),
        depth_estimator(rgbd::DepthFusionConfig{
            0.75F, 5, options.camera.depth_control.min_depth_m,
            options.camera.depth_control.max_depth_m, 3.0F}),
        geometry_estimator(CreateGeometryEstimator(options)),
        pipeline(*recognizer, depth_estimator, geometry_estimator.get()) {}

  static std::unique_ptr<rgbd::IVisionRecognizer> CreateRecognizer(
      const Options& options) {
    rgbd::app::RecognizerOptions recognizer_options;
    recognizer_options.model_path = options.model_path;
    recognizer_options.labels_path = options.labels_path;
    recognizer_options.device = options.device;
    recognizer_options.input_size = options.input_size;
    recognizer_options.confidence = options.confidence;
    recognizer_options.iou = options.iou;
    recognizer_options.enable_filter = options.filter;
    return rgbd::app::CreateRecognizer(recognizer_options);
  }

  static std::unique_ptr<rgbd::DepthPointCloudGeometryEstimator>
  CreateGeometryEstimator(const Options& options) {
    rgbd::ObjectGeometryConfig geometry_config;
    geometry_config.pixel_stride =
        static_cast<std::size_t>(options.cluster_stride);
    geometry_config.voxel_size_m = options.cluster_voxel_m;
    geometry_config.min_cluster_points =
        static_cast<std::size_t>(options.min_cluster_points);
    geometry_config.min_depth_m = options.camera.depth_control.min_depth_m;
    geometry_config.max_depth_m = options.camera.depth_control.max_depth_m;
    return std::make_unique<rgbd::DepthPointCloudGeometryEstimator>(
        geometry_config);
  }

  std::unique_ptr<rgbd::IVisionRecognizer> recognizer;
  rgbd::RobustDepthFusionEstimator depth_estimator;
  std::unique_ptr<rgbd::DepthPointCloudGeometryEstimator> geometry_estimator;
  rgbd::PerceptionPipeline pipeline;
};

}  // namespace

int main(int argc, char** argv) {
  try {
    const rgbd::app::ConfigArgument config_argument =
        rgbd::app::ParseConfigArgument(argc, argv);
    rgbd::Config config;
    rgbd::app::LoadConfig(config, config_argument);
    rgbd::InitializeLogging(rgbd::LoggingConfig{});
    const Options options = ParseOptions(argc, argv, LoadOptions(config));

    auto camera = options.camera_uri.empty()
                      ? rgbd::CreateCamera(options.camera)
                      : rgbd::CreateCameraFromUri(options.camera_uri);
    std::unique_ptr<InferenceState> inference_state;
    if (options.capture_directory.empty() && !options.model_path.empty()) {
      inference_state = std::make_unique<InferenceState>(options);
    }
    rgbd::LichtblickServerConfig server_config;
    server_config.port = options.port;
    server_config.min_depth_m = options.camera.depth_control.min_depth_m;
    server_config.max_depth_m = options.camera.depth_control.max_depth_m;
    rgbd::LichtblickServer server(server_config);
    server.Start();
    rgbd::LocalWebServerConfig web_config;
    web_config.web_root = options.web_root;
    web_config.port = options.http_port;
    web_config.websocket_url = server.Url();
    rgbd::LocalWebServer web_server(web_config);
    std::unique_ptr<rgbd::FrameDatasetWriter> dataset_writer;
    std::unique_ptr<TerminalSpaceReader> key_reader;
    if (!options.capture_directory.empty()) {
      rgbd::FrameDatasetWriterConfig dataset_config;
      dataset_config.directory = options.capture_directory;
      dataset_writer =
          std::make_unique<rgbd::FrameDatasetWriter>(dataset_config);
      key_reader = std::make_unique<TerminalSpaceReader>();
    }
    std::vector<std::unique_ptr<rgbd::McapWriter>> writers;
    if (!options.output.empty()) {
      rgbd::McapImageWriterConfig writer_config;
      writer_config.path = options.output;
      writer_config.min_depth_m = options.camera.depth_control.min_depth_m;
      writer_config.max_depth_m = options.camera.depth_control.max_depth_m;
      writers.push_back(std::make_unique<rgbd::McapWriter>(writer_config));
    }
    if (!options.sensor_mcap_path.empty()) {
      rgbd::McapImageWriterConfig writer_config;
      writer_config.path = options.sensor_mcap_path;
      writer_config.min_depth_m = options.camera.depth_control.min_depth_m;
      writer_config.max_depth_m = options.camera.depth_control.max_depth_m;
      writer_config.record_perception_data = false;
      writers.push_back(std::make_unique<rgbd::McapWriter>(writer_config));
    }
    if (!options.perception_mcap_path.empty()) {
      rgbd::McapImageWriterConfig writer_config;
      writer_config.path = options.perception_mcap_path;
      writer_config.record_sensor_data = false;
      writers.push_back(std::make_unique<rgbd::McapWriter>(writer_config));
    }

    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    rgbd::LogInfo("rgbd_perception " + std::string(rgbd::kVersion));
    if (!options.model_path.empty()) {
      rgbd::LogInfo("model=" + options.model_path +
                    " device=" + options.device);
    }
    rgbd::LogInfo(inference_state == nullptr
                      ? "inference: disabled"
                      : "inference: enabled (results are preview only)");
    if (dataset_writer != nullptr) {
      rgbd::LogInfo("manual capture directory: " + dataset_writer->Directory() +
                    " (press Space to save the current RGB-D frame)");
    }
    for (const auto& writer : writers) {
      rgbd::LogInfo("recording: " + writer->Path());
    }
    web_server.Start();
    rgbd::LogInfo("WebSocket: " + server.Url());
    rgbd::LogInfo("Browser: " + web_server.BrowserUrl());
    camera->Open();
    camera->Start();
    if (options.camera_uri.empty()) {
      rgbd::LogInfo("camera=" + camera->Name() + " " +
                    rgbd::app::DescribeCamera(options.camera));
    } else {
      rgbd::LogInfo("camera=" + camera->Name());
    }

    int received = 0;
    while (!g_stop && (options.frames == 0 || received < options.frames)) {
      rgbd::FrameSet frame;
      if (!camera->Read(frame, std::chrono::milliseconds(options.timeout_ms))) {
        if (g_stop) {
          break;
        }
        throw std::runtime_error("failed to read camera frame");
      }
      std::vector<rgbd::ObjectObservation> observations;
      if (inference_state != nullptr) {
        observations = inference_state->pipeline.Process(frame);
      }
      server.Publish(frame, observations);
      if (key_reader != nullptr && key_reader->SpacePressed()) {
        dataset_writer->Write(frame);
        rgbd::LogInfo("captured " + dataset_writer->LastSamplePath());
      }
      for (const auto& writer : writers) {
        writer->Write(frame, observations);
      }
      ++received;
    }

    camera->Stop();
    camera->Close();
    web_server.Stop();
    server.Stop();
    for (const auto& writer : writers) {
      writer->Close();
      rgbd::LogInfo("saved " + writer->Path() + " (" +
                    std::to_string(writer->FrameCount()) + " frames)");
    }
    rgbd::ShutdownLogging();
    return received > 0 ? 0 : 1;
  } catch (const std::exception& error) {
    rgbd::LogError(error.what());
    rgbd::ShutdownLogging();
    return 1;
  }
}
