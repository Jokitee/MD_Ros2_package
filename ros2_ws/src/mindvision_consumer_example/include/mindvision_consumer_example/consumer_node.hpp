#pragma once

#include <cstdint>
#include <string>

#include "mindvision_msgs/msg/raw_bayer_image.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mindvision_consumer_example
{

/**
 * @brief Zero-copy ROS 2 subscriber node demonstrating fast-in/fast-out loaned read.
 *
 * Sole responsibility: subscribe with BestEffort + KeepLast(1) + const-ref callback,
 * verify zero-copy loan eligibility, and measure transport latency / sequence continuity.
 */
class RawBayerConsumerNode : public rclcpp::Node
{
public:
  using RawImageMsg = mindvision_msgs::msg::RawBayerImage;

  explicit RawBayerConsumerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_raw_image(const RawImageMsg & msg);

  rclcpp::Subscription<RawImageMsg>::SharedPtr subscription_;
  bool debayer_center_roi_{false};
  uint64_t last_seq_{0};
  uint64_t received_count_{0};
  uint64_t dropped_seq_count_{0};
  rclcpp::Time last_log_time_;
};

}  // namespace mindvision_consumer_example

