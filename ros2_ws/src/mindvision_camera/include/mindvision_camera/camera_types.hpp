#pragma once

#include <cstdint>

namespace mindvision_camera
{

enum class PixelFormat : uint8_t
{
  UNKNOWN = 0,
  MONO8 = 1,
  BAYRG8 = 2,
  BAYBG8 = 3,
  BAYGR8 = 4,
  BAYGB8 = 5
};

enum class CameraState : uint8_t
{
  UNINITIALIZED = 0,
  STREAMING = 1,
  RECOVERING = 2
};

enum class SdkGrabStatus : uint8_t
{
  OK = 0,
  TIMEOUT = 1,
  ERROR = 2
};

struct CameraConfig
{
  int camera_index{0};
  bool auto_exposure{false};
  double exposure_us{2000.0};
  int analog_gain{4};
  int trigger_mode{0};  // 0: continuous, 1: soft trigger, 2: hardware trigger
  int frame_speed{-1};  // -1: keep camera default, 0: low/VM-stable, 1..N: higher speed gears
  uint32_t grab_timeout_ms{100};
};

struct RecoveryConfig
{
  uint32_t timeout_recovery_threshold{30};
  uint32_t error_recovery_threshold{3};
  uint32_t reconnect_initial_ms{200};
  uint32_t reconnect_max_ms{2000};
  uint32_t loan_fail_backoff_us{1500};
  double stats_log_interval_sec{5.0};
};

/// Non-owning view into a locked SDK ring-buffer frame; valid only during FrameSink invocation.
struct RawFrameView
{
  const uint8_t * data{nullptr};
  uint32_t width{0};
  uint32_t height{0};
  uint32_t byte_size{0};
  uint8_t pixel_format{0};  // Maps to mindvision_msgs::msg::RawBayerImage::PIXEL_FORMAT_*
  uint64_t sdk_timestamp_100us{0};
};

/// Zero-allocation non-owning callback bridge to keep SDK headers isolated inside MindVisionDevice.
struct FrameSink
{
  void * ctx{nullptr};
  bool (* on_frame)(void * ctx, const RawFrameView & frame){nullptr};
};

}  // namespace mindvision_camera
