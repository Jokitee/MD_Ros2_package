#include "mindvision_camera/mindvision_device.hpp"

#include <chrono>
#include <thread>

#include "CameraApi.h"
#include "mindvision_camera/sdk_raii.hpp"

namespace mindvision_camera
{

namespace
{

constexpr INT kMaxEnumeratedCameras = 16;

uint8_t map_sdk_media_type(UINT media_type) noexcept
{
  switch (media_type) {
    case CAMERA_MEDIA_TYPE_MONO8:
      return static_cast<uint8_t>(PixelFormat::MONO8);
    case CAMERA_MEDIA_TYPE_BAYRG8:
      return static_cast<uint8_t>(PixelFormat::BAYRG8);
    case CAMERA_MEDIA_TYPE_BAYBG8:
      return static_cast<uint8_t>(PixelFormat::BAYBG8);
    case CAMERA_MEDIA_TYPE_BAYGR8:
      return static_cast<uint8_t>(PixelFormat::BAYGR8);
    case CAMERA_MEDIA_TYPE_BAYGB8:
      return static_cast<uint8_t>(PixelFormat::BAYGB8);
    default:
      return static_cast<uint8_t>(PixelFormat::UNKNOWN);
  }
}

void store_status(int32_t * out_sdk_status, int status) noexcept
{
  if (out_sdk_status != nullptr) {
    *out_sdk_status = static_cast<int32_t>(status);
  }
}

}  // namespace

MindVisionDevice::MindVisionDevice(const CameraConfig & config)
: config_(config)
{}

MindVisionDevice::~MindVisionDevice()
{
  close();
}

bool MindVisionDevice::ensure_sdk_initialized()
{
  if (sdk_initialized_) {
    return true;
  }
  const int status = CameraSdkInit(0);
  sdk_initialized_ = (status == CAMERA_STATUS_SUCCESS);
  return sdk_initialized_;
}

bool MindVisionDevice::open(int32_t * out_sdk_status)
{
  if (is_open()) {
    store_status(out_sdk_status, CAMERA_STATUS_SUCCESS);
    return true;
  }

  if (!ensure_sdk_initialized()) {
    store_status(out_sdk_status, CAMERA_STATUS_FAILED);
    return false;
  }

  tSdkCameraDevInfo dev_list[kMaxEnumeratedCameras]{};
  INT dev_count = kMaxEnumeratedCameras;
  int status = CameraEnumerateDevice(dev_list, &dev_count);
  if (status != CAMERA_STATUS_SUCCESS || dev_count <= 0) {
    store_status(out_sdk_status, status == CAMERA_STATUS_SUCCESS ? CAMERA_STATUS_NO_DEVICE_FOUND : status);
    return false;
  }

  if (config_.camera_index < 0 || config_.camera_index >= dev_count) {
    store_status(out_sdk_status, CAMERA_STATUS_PARAMETER_INVALID);
    return false;
  }

  int handle = -1;
  status = CameraInit(&dev_list[config_.camera_index], -1, -1, &handle);
  if (status != CAMERA_STATUS_SUCCESS || handle < 0) {
    store_status(out_sdk_status, status);
    return false;
  }
  h_camera_ = handle;

  if (!apply_camera_settings(out_sdk_status)) {
    close();
    return false;
  }

  status = CameraPlay(h_camera_);
  if (status != CAMERA_STATUS_SUCCESS) {
    store_status(out_sdk_status, status);
    close();
    return false;
  }

  (void)CameraClearBuffer(h_camera_);
  store_status(out_sdk_status, CAMERA_STATUS_SUCCESS);
  return true;
}

bool MindVisionDevice::apply_camera_settings(int32_t * out_sdk_status)
{
  tSdkCameraCapbility capability{};
  int status = CameraGetCapability(h_camera_, &capability);
  if (status != CAMERA_STATUS_SUCCESS) {
    store_status(out_sdk_status, status);
    return false;
  }

  status = CameraSetTriggerMode(h_camera_, config_.trigger_mode);
  if (status != CAMERA_STATUS_SUCCESS) {
    store_status(out_sdk_status, status);
    return false;
  }

  status = CameraSetAeState(h_camera_, config_.auto_exposure ? TRUE : FALSE);
  if (status != CAMERA_STATUS_SUCCESS) {
    store_status(out_sdk_status, status);
    return false;
  }

  if (!config_.auto_exposure) {
    status = CameraSetExposureTime(h_camera_, config_.exposure_us);
    if (status != CAMERA_STATUS_SUCCESS) {
      store_status(out_sdk_status, status);
      return false;
    }
  }

  status = CameraSetAnalogGain(h_camera_, config_.analog_gain);
  if (status != CAMERA_STATUS_SUCCESS) {
    store_status(out_sdk_status, status);
    return false;
  }

  if (config_.frame_speed >= 0 && config_.frame_speed < capability.iFrameSpeedDesc) {
    status = CameraSetFrameSpeed(h_camera_, config_.frame_speed);
    if (status != CAMERA_STATUS_SUCCESS) {
      store_status(out_sdk_status, status);
      return false;
    }
  }

  store_status(out_sdk_status, CAMERA_STATUS_SUCCESS);
  return true;
}

void MindVisionDevice::close() noexcept
{
  if (h_camera_ >= 0) {
    CameraStop(h_camera_);
    CameraUnInit(h_camera_);
    h_camera_ = -1;
  }
}

bool MindVisionDevice::reconnect(int32_t * out_sdk_status)
{
  close();
  // Allow SDK / libusb worker threads to settle before re-enumerating.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  return open(out_sdk_status);
}

bool MindVisionDevice::clear_buffer(int32_t * out_sdk_status) noexcept
{
  if (!is_open()) {
    store_status(out_sdk_status, CAMERA_STATUS_NOT_INITIALIZED);
    return false;
  }
  const int status = CameraClearBuffer(h_camera_);
  store_status(out_sdk_status, status);
  return status == CAMERA_STATUS_SUCCESS;
}

SdkGrabStatus MindVisionDevice::grab_frame(
  uint32_t timeout_ms,
  const FrameSink & sink,
  bool & out_sink_accepted,
  int32_t * out_sdk_status)
{
  out_sink_accepted = false;
  if (!is_open()) {
    store_status(out_sdk_status, CAMERA_STATUS_NOT_INITIALIZED);
    return SdkGrabStatus::ERROR;
  }

  tSdkFrameHead frame_head{};
  BYTE * raw_buffer = nullptr;
  const int status = CameraGetImageBuffer(h_camera_, &frame_head, &raw_buffer, timeout_ms);
  store_status(out_sdk_status, status);

  if (status == CAMERA_STATUS_TIME_OUT) {
    return SdkGrabStatus::TIMEOUT;
  }
  if (status != CAMERA_STATUS_SUCCESS || raw_buffer == nullptr) {
    return SdkGrabStatus::ERROR;
  }

  // Unconditionally releases the SDK ring-buffer slot when this scope exits.
  SdkFrameGuard frame_guard(h_camera_, raw_buffer);

  if (sink.on_frame != nullptr && frame_head.iWidth > 0 && frame_head.iHeight > 0) {
    RawFrameView view{};
    view.data = raw_buffer;
    view.width = static_cast<uint32_t>(frame_head.iWidth);
    view.height = static_cast<uint32_t>(frame_head.iHeight);
    view.byte_size = static_cast<uint32_t>(frame_head.uBytes);
    view.pixel_format = map_sdk_media_type(frame_head.uiMediaType);
    view.sdk_timestamp_100us = static_cast<uint64_t>(frame_head.uiTimeStamp);
    out_sink_accepted = sink.on_frame(sink.ctx, view);
  }

  return SdkGrabStatus::OK;
}

}  // namespace mindvision_camera
