#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <thread>

#include "mindvision_camera/camera_types.hpp"
#include "mindvision_camera/loaned_image_publisher.hpp"
#include "mindvision_camera/mindvision_device.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mindvision_camera
{

/**
 * @brief ROS 2 node orchestrator connecting MindVisionDevice, LoanedImagePublisher, and self-healing.
 *
 * Sole responsibility: parameter loading, capture thread lifecycle, timestamping,
 * and state-machine coordination (UNINITIALIZED -> STREAMING -> RECOVERING).
 */
class MindVisionNode : public rclcpp::Node
{
public:
  explicit MindVisionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MindVisionNode() override;

  MindVisionNode(const MindVisionNode &) = delete;
  MindVisionNode & operator=(const MindVisionNode &) = delete;

private:
  void load_parameters();
  void start_capture();
  void stop_capture() noexcept;
  void capture_loop();
  void interruptible_sleep_ms(uint32_t total_ms) const noexcept;
  void log_periodic_stats(uint64_t published_frames, uint64_t dropped_frames);

  CameraConfig camera_config_;
  RecoveryConfig recovery_config_;
  std::string topic_name_;

  std::unique_ptr<MindVisionDevice> device_;
  std::unique_ptr<LoanedImagePublisher> loaned_pub_;

  std::atomic<bool> stop_requested_{false};
  std::thread capture_thread_;

  uint64_t seq_{0};
  rclcpp::Time last_stats_log_time_;
};

}  // namespace mindvision_camera

