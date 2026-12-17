#include "mindvision_camera/loaned_image_publisher.hpp"

#include <utility>

namespace mindvision_camera
{

LoanedImagePublisher::LoanedImagePublisher(rclcpp::Node & node, const std::string & topic_name)
: logger_(node.get_logger()),
  clock_(node.get_clock())
{
  // Non-blocking sensor QoS aligned with Iceoryx DISCARD_OLDEST_DATA semantics:
  // never queue stale frames or stall the publisher on slow subscribers.
  rclcpp::QoS qos(rclcpp::KeepLast(1));
  qos.best_effort();
  qos.durability_volatile();

  publisher_ = node.create_publisher<RawImageMsg>(topic_name, qos);
}

bool LoanedImagePublisher::verify_zero_copy_ready() const
{
  if (publisher_->can_loan_messages()) {
    RCLCPP_INFO(
      logger_,
      "Zero-copy Loaned Messages ENABLED on topic '%s' (Iceoryx/RMW SHM ready).",
      publisher_->get_topic_name());
    return true;
  }

  RCLCPP_ERROR(
    logger_,
    "Publisher on '%s' reports can_loan_messages() == false! "
    "Check RMW_IMPLEMENTATION=rmw_cyclonedds_cpp, CYCLONEDDS_URI (SharedMemory Enable=true), "
    "iox-roudi daemon status, and ensure ROS_DISABLE_LOANED_MESSAGES is not set.",
    publisher_->get_topic_name());
  return false;
}

LoanedImagePublisher::RawImageMsg * LoanedImagePublisher::acquire_loan()
{
  if (pending_loan_.has_value()) {
    return &pending_loan_->get();
  }

  try {
    pending_loan_.emplace(publisher_->borrow_loaned_message());
  } catch (const rclcpp::exceptions::RCLError & e) {
    ++borrow_fail_streak_;
    ++total_borrow_failures_;
    needs_sdk_buffer_clear_ = true;
    pending_loan_.reset();
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000,
      "Failed to borrow RMW SHM chunk (streak=%llu, total=%llu): %s",
      static_cast<unsigned long long>(borrow_fail_streak_),
      static_cast<unsigned long long>(total_borrow_failures_),
      e.what());
    return nullptr;
  }

  if (!pending_loan_->is_valid()) {
    ++borrow_fail_streak_;
    ++total_borrow_failures_;
    needs_sdk_buffer_clear_ = true;
    pending_loan_.reset();
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 1000,
      "Borrowed LoanedMessage is invalid (streak=%llu, total=%llu); skipping frame.",
      static_cast<unsigned long long>(borrow_fail_streak_),
      static_cast<unsigned long long>(total_borrow_failures_));
    return nullptr;
  }

  return &pending_loan_->get();
}

void LoanedImagePublisher::publish_pending()
{
  if (!pending_loan_.has_value()) {
    return;
  }

  publisher_->publish(std::move(*pending_loan_));
  pending_loan_.reset();
  borrow_fail_streak_ = 0;
}

void LoanedImagePublisher::discard_pending() noexcept
{
  pending_loan_.reset();
}

bool LoanedImagePublisher::consume_buffer_clear_needed() noexcept
{
  const bool needed = needs_sdk_buffer_clear_;
  needs_sdk_buffer_clear_ = false;
  return needed;
}

}  // namespace mindvision_camera
