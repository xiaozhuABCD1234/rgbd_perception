#include "rgbd/io/lichtblick_server.hpp"

#include <foxglove/channel.hpp>
#include <foxglove/error.hpp>
#include <foxglove/schema.hpp>
#include <foxglove/websocket.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "foxglove_messages.hpp"

namespace rgbd {
namespace {

foxglove::RawChannel CreateChannel(const std::string& topic,
                                   const std::string& schema_name,
                                   const std::string& schema_data) {
  foxglove::Schema schema;
  schema.name = schema_name;
  schema.encoding = "protobuf";
  schema.data = reinterpret_cast<const std::byte*>(schema_data.data());
  schema.data_len = schema_data.size();

  auto result =
      foxglove::RawChannel::create(topic, "protobuf", std::move(schema));
  if (!result.has_value()) {
    throw std::runtime_error("failed to create Foxglove channel " + topic +
                             ": " + foxglove::strerror(result.error()));
  }
  return std::move(result.value());
}

void Log(foxglove::RawChannel& channel, std::int64_t timestamp,
         const std::string& payload) {
  const auto* data = reinterpret_cast<const std::byte*>(payload.data());
  const foxglove::FoxgloveError error =
      channel.log(data, payload.size(), static_cast<std::uint64_t>(timestamp));
  if (error != foxglove::FoxgloveError::Ok) {
    throw std::runtime_error(
        std::string("failed to publish Foxglove message: ") +
        foxglove::strerror(error));
  }
}

}  // namespace

class LichtblickServer::Impl {
 public:
  explicit Impl(LichtblickServerConfig server_config)
      : config(std::move(server_config)) {
    if (config.port <= 0 || config.port > 65535) {
      throw std::invalid_argument("invalid Lichtblick server port");
    }
  }

  void Start() {
    if (server.has_value()) {
      return;
    }

    const auto create_server = [this](std::uint16_t port) {
      foxglove::WebSocketServerOptions options;
      options.port = port;
      options.server_info =
          std::map<std::string, std::string>{{"name", config.name}};
      return foxglove::WebSocketServer::create(std::move(options));
    };
    auto server_result = create_server(static_cast<std::uint16_t>(config.port));
    int bound_port = config.port;
    const int last_candidate = std::min(65535, config.port + 64);
    while (!server_result.has_value() &&
           server_result.error() == foxglove::FoxgloveError::Bind &&
           bound_port < last_candidate) {
      ++bound_port;
      server_result = create_server(static_cast<std::uint16_t>(bound_port));
    }
    if (!server_result.has_value()) {
      throw std::runtime_error(
          "failed to start Lichtblick WebSocket server on port " +
          std::to_string(bound_port) + ": " +
          foxglove::strerror(server_result.error()));
    }
    server.emplace(std::move(server_result.value()));

    try {
      color_channel.emplace(
          CreateChannel("/camera/color/image_raw", "foxglove.RawImage",
                        internal::FoxgloveRawImageDescriptor()));
      depth_channel.emplace(
          CreateChannel("/camera/depth/image_raw", "foxglove.RawImage",
                        internal::FoxgloveRawImageDescriptor()));
      calibration_channel.emplace(CreateChannel(
          "/camera/color/camera_info", "foxglove.CameraCalibration",
          internal::FoxgloveCameraCalibrationDescriptor()));
      scene_channel.emplace(
          CreateChannel("/perception/objects", "foxglove.SceneUpdate",
                        internal::FoxgloveSceneUpdateDescriptor()));
      annotations_channel.emplace(
          CreateChannel("/perception/detections", "foxglove.ImageAnnotations",
                        internal::FoxgloveImageAnnotationsDescriptor()));
    } catch (...) {
      Stop();
      throw;
    }
  }

  void Stop() {
    annotations_channel.reset();
    scene_channel.reset();
    calibration_channel.reset();
    depth_channel.reset();
    color_channel.reset();
    if (server.has_value()) {
      (void)server->stop();
      server.reset();
    }
  }

  void Publish(const FrameSet& frame,
               const std::vector<ObjectObservation>& observations) {
    if (!frame.Valid()) {
      throw std::invalid_argument("cannot publish an invalid frame");
    }
    if (!server.has_value() || !color_channel.has_value()) {
      throw std::logic_error("Lichtblick server is not running");
    }

    const std::int64_t timestamp = NowNs();
    const std::string color_payload = internal::SerializeFoxgloveRawImage(
        frame, timestamp, config.frame_id, "rgb8",
        static_cast<std::uint32_t>(frame.color.width * ColorImage::channels),
        frame.color.pixels.data(), frame.color.pixels.size());

    std::vector<std::uint16_t> depth_mm(frame.depth.values.size());
    for (std::size_t index = 0; index < frame.depth.values.size(); ++index) {
      const float meters = frame.depth.values[index];
      std::uint16_t value = 0;
      if (meters >= config.min_depth_m && meters <= config.max_depth_m) {
        const float scaled = meters * 1000.0F;
        value = scaled >= 65535.0F ? 65535U
                                   : static_cast<std::uint16_t>(scaled + 0.5F);
      }
      depth_mm[index] = value;
    }
    const std::string depth_payload = internal::SerializeFoxgloveRawImage(
        frame, timestamp, config.frame_id, "mono16",
        static_cast<std::uint32_t>(frame.depth.width * sizeof(std::uint16_t)),
        depth_mm.data(), depth_mm.size() * sizeof(std::uint16_t));
    const std::string calibration_payload =
        internal::SerializeFoxgloveCameraCalibration(frame, timestamp,
                                                     config.frame_id);
    const std::string scene_payload = internal::SerializeFoxgloveSceneUpdate(
        timestamp, config.frame_id, observations);
    const std::string annotations_payload =
        internal::SerializeFoxgloveImageAnnotations(timestamp, observations);

    Log(*color_channel, timestamp, color_payload);
    Log(*depth_channel, timestamp, depth_payload);
    Log(*calibration_channel, timestamp, calibration_payload);
    Log(*scene_channel, timestamp, scene_payload);
    Log(*annotations_channel, timestamp, annotations_payload);
  }

  [[nodiscard]] std::string Url() const {
    return "ws://127.0.0.1:" + std::to_string(Port());
  }

  [[nodiscard]] int Port() const noexcept {
    return server.has_value() ? static_cast<int>(server->port()) : config.port;
  }

 private:
  static std::int64_t NowNs() {
    using Clock = std::chrono::system_clock;
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               Clock::now().time_since_epoch())
        .count();
  }

  LichtblickServerConfig config;
  std::optional<foxglove::WebSocketServer> server;
  std::optional<foxglove::RawChannel> color_channel;
  std::optional<foxglove::RawChannel> depth_channel;
  std::optional<foxglove::RawChannel> calibration_channel;
  std::optional<foxglove::RawChannel> scene_channel;
  std::optional<foxglove::RawChannel> annotations_channel;
};

LichtblickServer::LichtblickServer(LichtblickServerConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

LichtblickServer::~LichtblickServer() { impl_->Stop(); }

void LichtblickServer::Start() { impl_->Start(); }

void LichtblickServer::Stop() { impl_->Stop(); }

void LichtblickServer::Publish(const FrameSet& frame) {
  impl_->Publish(frame, {});
}

void LichtblickServer::Publish(
    const FrameSet& frame, const std::vector<ObjectObservation>& observations) {
  impl_->Publish(frame, observations);
}

std::string LichtblickServer::Url() const { return impl_->Url(); }

int LichtblickServer::Port() const noexcept { return impl_->Port(); }

}  // namespace rgbd
