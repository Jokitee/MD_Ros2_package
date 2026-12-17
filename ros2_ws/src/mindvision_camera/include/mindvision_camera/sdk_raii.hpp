#pragma once

#include "CameraApi.h"

namespace mindvision_camera
{

/**
 * @brief RAII scope guard guaranteeing CameraReleaseImageBuffer is invoked once per acquired frame.
 */
class SdkFrameGuard
{
public:
  SdkFrameGuard(int camera_handle, BYTE * raw_buffer) noexcept
  : camera_handle_(camera_handle), raw_buffer_(raw_buffer)
  {}

  SdkFrameGuard(const SdkFrameGuard &) = delete;
  SdkFrameGuard & operator=(const SdkFrameGuard &) = delete;

  SdkFrameGuard(SdkFrameGuard && other) noexcept
  : camera_handle_(other.camera_handle_), raw_buffer_(other.raw_buffer_)
  {
    other.raw_buffer_ = nullptr;
  }

  SdkFrameGuard & operator=(SdkFrameGuard &&) = delete;

  ~SdkFrameGuard() noexcept
  {
    if (camera_handle_ >= 0 && raw_buffer_ != nullptr) {
      CameraReleaseImageBuffer(camera_handle_, raw_buffer_);
      raw_buffer_ = nullptr;
    }
  }

private:
  int camera_handle_{-1};
  BYTE * raw_buffer_{nullptr};
};

}  // namespace mindvision_camera

