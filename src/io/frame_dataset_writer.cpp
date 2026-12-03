#include "rgbd/io/frame_dataset_writer.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace rgbd {
namespace {

std::string JsonEscape(const std::string& value) {
  std::ostringstream escaped;
  for (const unsigned char character : value) {
    switch (character) {
      case '"':
        escaped << "\\\"";
        break;
      case '\\':
        escaped << "\\\\";
        break;
      case '\b':
        escaped << "\\b";
        break;
      case '\f':
        escaped << "\\f";
        break;
      case '\n':
        escaped << "\\n";
        break;
      case '\r':
        escaped << "\\r";
        break;
      case '\t':
        escaped << "\\t";
        break;
      default:
        if (character < 0x20U) {
          escaped << "\\u00" << std::hex << std::setw(2)
                  << std::setfill('0') << static_cast<unsigned int>(character)
                  << std::dec;
        } else {
          escaped << static_cast<char>(character);
        }
        break;
    }
  }
  return escaped.str();
}

void EnsureStream(const std::ofstream& stream, const std::string& path) {
  if (!stream) {
    throw std::runtime_error("failed to write dataset file: " + path);
  }
}

void WriteColor(const FrameSet& frame, const std::filesystem::path& path) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) {
    throw std::runtime_error("failed to open dataset file: " + path.string());
  }
  output << "P6\n" << frame.color.width << ' ' << frame.color.height
         << "\n255\n";
  output.write(reinterpret_cast<const char*>(frame.color.pixels.data()),
               static_cast<std::streamsize>(frame.color.pixels.size()));
  output.flush();
  EnsureStream(output, path.string());
}

void WriteDepth(const FrameSet& frame, const std::filesystem::path& path) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) {
    throw std::runtime_error("failed to open dataset file: " + path.string());
  }
  for (const float depth_m : frame.depth.values) {
    std::uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(depth_m), "float must be 32 bits");
    std::memcpy(&bits, &depth_m, sizeof(bits));
    const std::array<char, 4> bytes{{
        static_cast<char>(bits & 0xFFU),
        static_cast<char>((bits >> 8U) & 0xFFU),
        static_cast<char>((bits >> 16U) & 0xFFU),
        static_cast<char>((bits >> 24U) & 0xFFU),
    }};
    output.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  }
  output.flush();
  EnsureStream(output, path.string());
}

void WriteMetadata(const FrameSet& frame,
                   const std::filesystem::path& path) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) {
    throw std::runtime_error("failed to open dataset file: " + path.string());
  }
  output << std::setprecision(9)
         << "{\n"
         << "  \"camera_id\": \"" << JsonEscape(frame.camera_id) << "\",\n"
         << "  \"sequence\": " << frame.sequence << ",\n"
         << "  \"device_timestamp_ns\": " << frame.device_timestamp.count()
         << ",\n"
         << "  \"host_monotonic_timestamp_ns\": "
         << frame.host_timestamp.count() << ",\n"
         << "  \"color\": {\"file\": \"rgb.ppm\", \"encoding\": "
            "\"ppm_rgb8\", \"width\": "
         << frame.color.width << ", \"height\": " << frame.color.height
         << "},\n"
         << "  \"depth\": {\"file\": \"depth_m.f32\", \"encoding\": "
            "\"float32_le\", \"unit\": \"m\", \"aligned_to\": "
            "\"color\", \"width\": "
         << frame.depth.width << ", \"height\": " << frame.depth.height
         << "},\n"
         << "  \"color_intrinsics\": {\"fx\": "
         << frame.color_intrinsics.fx << ", \"fy\": "
         << frame.color_intrinsics.fy << ", \"cx\": "
         << frame.color_intrinsics.cx << ", \"cy\": "
         << frame.color_intrinsics.cy << "}\n"
         << "}\n";
  output.flush();
  EnsureStream(output, path.string());
}

}  // namespace

class FrameDatasetWriter::Impl {
 public:
  explicit Impl(FrameDatasetWriterConfig writer_config)
      : directory(std::move(writer_config.directory)) {
    if (directory.empty()) {
      throw std::invalid_argument("dataset directory must not be empty");
    }
    std::filesystem::create_directories(directory);
    if (!std::filesystem::is_directory(directory)) {
      throw std::runtime_error("dataset path is not a directory: " + directory);
    }
  }

  void Write(const FrameSet& frame) {
    if (!frame.Valid()) {
      throw std::invalid_argument("cannot capture an invalid frame");
    }

    std::filesystem::path sample_path;
    do {
      std::ostringstream sample_name;
      sample_name << "sample_" << std::setw(6) << std::setfill('0')
                  << next_index++;
      sample_path = std::filesystem::path(directory) / sample_name.str();
    } while (std::filesystem::exists(sample_path));
    std::filesystem::create_directory(sample_path);

    WriteColor(frame, sample_path / "rgb.ppm");
    WriteDepth(frame, sample_path / "depth_m.f32");
    WriteMetadata(frame, sample_path / "metadata.json");
    last_sample_path = sample_path.string();
    ++frame_count;
  }

  std::string directory;
  std::string last_sample_path;
  std::uint64_t next_index = 1;
  std::size_t frame_count = 0;
};

FrameDatasetWriter::FrameDatasetWriter(FrameDatasetWriterConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

FrameDatasetWriter::~FrameDatasetWriter() = default;

void FrameDatasetWriter::Write(const FrameSet& frame) { impl_->Write(frame); }

std::size_t FrameDatasetWriter::FrameCount() const noexcept {
  return impl_ == nullptr ? 0 : impl_->frame_count;
}

const std::string& FrameDatasetWriter::Directory() const noexcept {
  static const std::string kEmpty;
  return impl_ == nullptr ? kEmpty : impl_->directory;
}

const std::string& FrameDatasetWriter::LastSamplePath() const noexcept {
  static const std::string kEmpty;
  return impl_ == nullptr ? kEmpty : impl_->last_sample_path;
}

}  // namespace rgbd
