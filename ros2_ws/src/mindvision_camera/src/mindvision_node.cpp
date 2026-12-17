#include "mindvision_camera/mindvision_node.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>

namespace mindvision_camera
{

namespace
{

using RawImageMsg = LoanedImagePublisher::RawImageMsg;

static_assert(static_cast<uint8_t>(PixelFormat::UNKNOWN) == RawImageMsg::PIXEL_FORMAT_UNKNOWN);
static_assert(static_cast<uint8_t>(PixelFormat::MONO8) == RawImageMsg::PIXEL_FORMAT_MONO8);
static_assert(static_cast<uint8_t>(PixelFormat::BAYRG8) == RawImageMsg::PIXEL_FORMAT_BAYRG8);
static_assert(static_cast<uint8_t>(PixelFormat::BAYBG8) == RawImageMsg::PIXEL_FORMAT_BAYBG8);
static_assert(static_cast<uint8_t>(PixelFormat::BAYGR8) == RawImageMsg::PIXEL_FORMAT_BAYGR8);
static_assert(static_cast<uint8_t>(PixelFormat::BAYGB8) == RawImageMsg::PIXEL_FORMAT_BAYGB8);

struct FrameWriteContext
{
  MindVisionNode * node{nullptr};
  LoanedImagePublisher::RawImageMsg * msg{nullptr};
  uint32_t camera_index{0};
  uint64_t seq{0};
};

bool write_frame_to_loaned_msg(void * ctx, const RawFrameView & frame)
{
  auto * write_ctx = static_cast<FrameWriteContext *>(ctx);
  auto * msg = write_ctx->msg;

  // Capture ROS timestamp immediately upon SDK frame acquisition.
  msg->stamp = write_ctx->node->get_clock()->now();

  if (frame.byte_size == 0 || frame.byte_size > msg->data.size()) {
    RCLCPP_ERROR_THROTTLE(
      write_ctx->node->get_logger(),
      *write_ctx->node->get_clock(),
      2000,
      "Frame size (%u bytes) exceeds RawBayerImage capacity (%zu bytes). Dropping frame.",
      frame.byte_size, msg->data.size());
    return false;
  }

  msg->seq = write_ctx->seq;
  msg->sdk_timestamp_100us = frame.sdk_timestamp_100us;
  msg->camera_index = write_ctx->camera_index;
  msg->width = frame.width;
  msg->height = frame.height;
  msg->step = frame.width;  // 8-bit 1-channel Raw Bayer
  msg->data_size = frame.byte_size;
  msg->pixel_format = frame.pixel_format;

  std::memcpy(msg->data.data(), frame.data, frame.byte_size);
  return true;
}

}  // namespace

MindVisionNode::MindVisionNode(const rclcpp::NodeOptions & options)
: Node("mindvision_camera_node", options),
  last_stats_log_time_(this->get_clock()->now())
{
  load_parameters();

  loaned_pub_ = std::make_unique<LoanedImagePublisher>(*this, topic_name_);
  loaned_pub_->verify_zero_copy_ready();

  device_ = std::make_unique<MindVisionDevice>(camera_config_);
  start_capture();
}

MindVisionNode::~MindVisionNode()
{
  stop_capture();
}

void MindVisionNode::load_parameters()
{
  topic_name_ = this->declare_parameter<std::string>("topic_name", "mindvision/raw_image");

  camera_config_.camera_index = this->declare_parameter<int>("camera_index", 0);
  camera_config_.auto_exposure = this->declare_parameter<bool>("auto_exposure", false);
  camera_config_.exposure_us = this->declare_parameter<double>("exposure_us", 2000.0);
  camera_config_.analog_gain = this->declare_parameter<int>("analog_gain", 4);
  camera_config_.trigger_mode = this->declare_parameter<int>("trigger_mode", 0);
  camera_config_.frame_speed = this->declare_parameter<int>("frame_speed", -1);
  camera_config_.grab_timeout_ms =
    static_cast<uint32_t>(this->declare_parameter<int>("grab_timeout_ms", 100));

  recovery_config_.timeout_recovery_threshold =
    static_cast<uint32_t>(this->declare_parameter<int>("timeout_recovery_threshold", 30));
  recovery_config_.error_recovery_threshold =
    static_cast<uint32_t>(this->declare_parameter<int>("error_recovery_threshold", 3));
  recovery_config_.reconnect_initial_ms =
    static_cast<uint32_t>(this->declare_parameter<int>("reconnect_initial_ms", 200));
  recovery_config_.reconnect_max_ms =
    static_cast<uint32_t>(this->declare_parameter<int>("reconnect_max_ms", 2000));
  recovery_config_.loan_fail_backoff_us =
    static_cast<uint32_t>(this->declare_parameter<int>("loan_fail_backoff_us", 1500));
  recovery_config_.stats_log_interval_sec =
    this->declare_parameter<double>("stats_log_interval_sec", 5.0);
}

void MindVisionNode::start_capture()
{
  stop_requested_.store(false, std::memory_order_release);
  capture_thread_ = std::thread(&MindVisionNode::capture_loop, this);
}

void MindVisionNode::stop_capture() noexcept
{
  stop_requested_.store(true, std::memory_order_release);
  if (capture_thread_.joinable()) {
    capture_thread_.join();
  }
  if (loaned_pub_) {
    loaned_pub_->discard_pending();
  }
  if (device_) {
    device_->close();
  }
}

void MindVisionNode::interruptible_sleep_ms(uint32_t total_ms) const noexcept
{
  constexpr uint32_t kSliceMs = 50;
  uint32_t remaining = total_ms;
  while (remaining > 0 && !stop_requested_.load(std::memory_order_acquire) && rclcpp::ok()) {
    const uint32_t step = std::min(remaining, kSliceMs);
    std::this_thread::sleep_for(std::chrono::milliseconds(step));
    remaining -= step;
  }
}

void MindVisionNode::log_periodic_stats(uint64_t published_frames, uint64_t dropped_frames)
{
  const auto now = this->get_clock()->now();
  if ((now - last_stats_log_time_).seconds() >= recovery_config_.stats_log_interval_sec) {
    RCLCPP_INFO(
      this->get_logger(),
      "Camera stats: published=%llu, dropped=%llu, rwm_borrow_failures=%llu",
      static_cast<unsigned long long>(published_frames),
      static_cast<unsigned long long>(dropped_frames),
      static_cast<unsigned long long>(loaned_pub_->total_borrow_failures()));
    last_stats_log_time_ = now;
  }
}

void MindVisionNode::capture_loop()
{
  CameraState state = CameraState::UNINITIALIZED;
  int32_t sdk_status = 0;

  if (device_->open(&sdk_status)) {
    state = CameraState::STREAMING;
    RCLCPP_INFO(
      this->get_logger(),
      "MindVision camera[%d] opened and streaming Raw Bayer frames.",
      camera_config_.camera_index);
  } else {
    state = CameraState::RECOVERING;
    RCLCPP_WARN(
      this->get_logger(),
      "Initial camera[%d] open failed (sdk_status=%d). Entering self-healing recovery loop.",
      camera_config_.camera_index, sdk_status);
  }

  uint32_t timeout_streak = 0;
  uint32_t error_streak = 0;
  uint32_t reconnect_backoff_ms = recovery_config_.reconnect_initial_ms;
  uint64_t published_frames = 0;
  uint64_t dropped_frames = 0;

  while (!stop_requested_.load(std::memory_order_acquire) && rclcpp::ok()) {
    if (state == CameraState::RECOVERING) {
      // Never hold an Iceoryx chunk while sleeping during hardware reconnection.
      loaned_pub_->discard_pending();
      interruptible_sleep_ms(reconnect_backoff_ms);
      if (stop_requested_.load(std::memory_order_acquire) || !rclcpp::ok()) {
        break;
      }

      if (device_->reconnect(&sdk_status)) {
        state = CameraState::STREAMING;
        timeout_streak = 0;
        error_streak = 0;
        reconnect_backoff_ms = recovery_config_.reconnect_initial_ms;
        RCLCPP_INFO(
          this->get_logger(),
          "Camera[%d] self-healing reconnect succeeded.",
          camera_config_.camera_index);
      } else {
        reconnect_backoff_ms = std::min(reconnect_backoff_ms * 2, recovery_config_.reconnect_max_ms);
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Camera[%d] reconnect failed (sdk_status=%d); next retry in %u ms.",
          camera_config_.camera_index, sdk_status, reconnect_backoff_ms);
      }
      continue;
    }

    // Step 1: Borrow RMW SHM chunk BEFORE touching the SDK ring buffer.
    // If RMW pool is exhausted, SDK buffer stays unlocked and unblocked.
    auto * loaned_msg = loaned_pub_->acquire_loan();
    if (loaned_msg == nullptr) {
      ++dropped_frames;
      std::this_thread::sleep_for(std::chrono::microseconds(recovery_config_.loan_fail_backoff_us));
      continue;
    }

    // Step 2: Flush stale SDK frames after any RMW stall before grabbing the next live frame.
    if (loaned_pub_->consume_buffer_clear_needed()) {
      (void)device_->clear_buffer();
    }

    // Step 3: Grab SDK frame, memcpy Raw Bayer into SHM, and immediately release SDK slot via RAII.
    FrameWriteContext write_ctx{
      this,
      loaned_msg,
      static_cast<uint32_t>(camera_config_.camera_index),
      seq_ + 1
    };
    FrameSink sink{&write_ctx, &write_frame_to_loaned_msg};

    bool sink_accepted = false;
    const SdkGrabStatus grab_status = device_->grab_frame(
      camera_config_.grab_timeout_ms, sink, sink_accepted, &sdk_status);

    // Step 4: Publish or handle SDK state transitions.
    if (grab_status == SdkGrabStatus::OK) {
      timeout_streak = 0;
      error_streak = 0;
      if (sink_accepted) {
        ++seq_;
        loaned_pub_->publish_pending();
        ++published_frames;
      } else {
        ++dropped_frames;
      }
    } else if (grab_status == SdkGrabStatus::TIMEOUT) {
      ++timeout_streak;
      if (camera_config_.trigger_mode == 0 &&
          timeout_streak >= recovery_config_.timeout_recovery_threshold)
      {
        RCLCPP_WARN(
          this->get_logger(),
          "Camera[%d] reached %u consecutive grab timeouts; triggering self-healing reconnect.",
          camera_config_.camera_index, timeout_streak);
        state = CameraState::RECOVERING;
      }
    } else {
      ++error_streak;
      ++dropped_frames;
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Camera[%d] grab error (sdk_status=%d, streak=%u/%u).",
        camera_config_.camera_index, sdk_status,
        error_streak, recovery_config_.error_recovery_threshold);
      if (error_streak >= recovery_config_.error_recovery_threshold) {
        state = CameraState::RECOVERING;
      }
    }

    log_periodic_stats(published_frames, dropped_frames);
  }
}

}  // namespace mindvision_camera
