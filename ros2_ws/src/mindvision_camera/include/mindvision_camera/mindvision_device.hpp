#pragma once

#include <cstdint>

#include "mindvision_camera/camera_types.hpp"

namespace mindvision_camera
{

/**
 * @brief Pure MindVision SDK hardware wrapper with zero ROS 2 dependencies.
 *
 * Sole responsibility: manage camera handle lifecycle, parameter application,
 * ring-buffer frame acquisition with immediate RAII release, and buffer clearing.
 */
class MindVisionDevice
{
public:
  explicit MindVisionDevice(const CameraConfig & config);
  ~MindVisionDevice();

  MindVisionDevice(const MindVisionDevice &) = delete;
  MindVisionDevice & operator=(const MindVisionDevice &) = delete;

  bool open(int32_t * out_sdk_status = nullptr);
  void close() noexcept;
  bool reconnect(int32_t * out_sdk_status = nullptr);
  bool is_open() const noexcept { return h_camera_ >= 0; }

  bool clear_buffer(int32_t * out_sdk_status = nullptr) noexcept;

  /**
   * @brief Acquires one raw frame, invokes sink while buffer is valid, then immediately releases it.
   *
   * Note: Release occurs unconditionally before grab_frame() returns.
   */
  SdkGrabStatus grab_frame(
    uint32_t timeout_ms,
    const FrameSink & sink,
    bool & out_sink_accepted,
    int32_t * out_sdk_status = nullptr);

  void update_config(const CameraConfig & config) noexcept { config_ = config; }
  const CameraConfig & config() const noexcept { return config_; }

private:
  bool ensure_sdk_initialized();
  bool apply_camera_settings(int32_t * out_sdk_status);

  CameraConfig config_;
  int h_camera_{-1};
  bool sdk_initialized_{false};
};

}  // namespace mindvision_camera

