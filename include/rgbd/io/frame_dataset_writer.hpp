#ifndef RGBD_IO_FRAME_DATASET_WRITER_HPP_
#define RGBD_IO_FRAME_DATASET_WRITER_HPP_

#include <cstddef>
#include <memory>
#include <string>

#include "rgbd/core/frame.hpp"

namespace rgbd {

struct FrameDatasetWriterConfig {
  std::string directory;
};

class FrameDatasetWriter {
 public:
  explicit FrameDatasetWriter(FrameDatasetWriterConfig config);
  ~FrameDatasetWriter();

  FrameDatasetWriter(const FrameDatasetWriter&) = delete;
  FrameDatasetWriter& operator=(const FrameDatasetWriter&) = delete;

  void Write(const FrameSet& frame);

  [[nodiscard]] std::size_t FrameCount() const noexcept;
  [[nodiscard]] const std::string& Directory() const noexcept;
  [[nodiscard]] const std::string& LastSamplePath() const noexcept;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rgbd

#endif
