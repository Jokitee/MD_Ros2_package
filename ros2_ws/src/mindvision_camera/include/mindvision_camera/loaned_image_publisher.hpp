#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "mindvision_msgs/msg/raw_bayer_image.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace mindvision_camera
{

/**
 * @brief Manages CycloneDDS + Iceoryx zero-copy LoanedMessage publishing and pool-stall recovery.
 *
 * Sole responsibility: isolate RMW shared-memory borrowing/publishing from SDK capture,
 * enforce BestEffort + KeepLast(1) non-blocking QoS, and track recovery flags after pool exhaustion.
 */
class LoanedImagePublisher
{
public:
  using RawImageMsg = mindvision_msgs::msg::RawBayerImage;

  static_assert(
    rosidl_generator_traits::has_fixed_size<RawImageMsg>::value &&
    rosidl_generator_traits::has_bounded_size<RawImageMsg>::value,
    "RawBayerImage must remain a fixed-size POD type for Iceoryx zero-copy.");

  LoanedImagePublisher(rclcpp::Node & node, const std::string & topic_name);

  bool verify_zero_copy_ready() const;

  /**
   * @brief Returns a valid loaned message slot before SDK capture, or nullptr on pool exhaustion.
   *
   * Reuses an existing un-published pending loan (e.g. after a camera grab timeout) so
   * RMW shared-memory chunks are neither leaked nor needlessly churned.
   */
  RawImageMsg * acquire_loan();

  /// Publishes the currently held pending loan via zero-copy move.
  void publish_pending();

  /// Discards any un-published pending loan (e.g. before entering camera recovery sleep).
  void discard_pending() noexcept;

  /// Returns true once after recovering from an RMW borrow stall so stale SDK frames can be flushed.
  bool consume_buffer_clear_needed() noexcept;

  uint64_t borrow_fail_streak() const noexcept { return borrow_fail_streak_; }
  uint64_t total_borrow_failures() const noexcept { return total_borrow_failures_; }

private:
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<RawImageMsg>::SharedPtr publisher_;
  std::optional<rclcpp::LoanedMessage<RawImageMsg>> pending_loan_;

  uint64_t borrow_fail_streak_{0};
  uint64_t total_borrow_failures_{0};
  bool needs_sdk_buffer_clear_{false};
};

}  // namespace mindvision_camera

