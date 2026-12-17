#include "mindvision_consumer_example/consumer_node.hpp"

#include <functional>
#include <opencv2/core.hpp>

#include "mindvision_consumer_example/bayer_zero_copy_decoder.hpp"

namespace mindvision_consumer_example
{

RawBayerConsumerNode::RawBayerConsumerNode(const rclcpp::NodeOptions & options)
: Node("raw_bayer_consumer_node", options),
  last_log_time_(this->get_clock()->now())
{
  const auto topic_name =
    this->declare_parameter<std::string>("topic_name", "mindvision/raw_image");
  debayer_center_roi_ = this->declare_parameter<bool>("debayer_center_roi", false);

  rclcpp::QoS qos(rclcpp::KeepLast(1));
  qos.best_effort();
  qos.durability_volatile();

  // Bind callback taking `const RawImageMsg &` so rclcpp's handle_loaned_message()
  // reads directly from the Iceoryx SHM chunk and releases it immediately upon return.
  subscription_ = this->create_subscription<RawImageMsg>(
    topic_name,
    qos,
    std::bind(&RawBayerConsumerNode::on_raw_image, this, std::placeholders::_1));

  if (subscription_->can_loan_messages()) {
    RCLCPP_INFO(
      this->get_logger(),
      "Zero-copy loaned subscription READY on '%s'.",
      subscription_->get_topic_name());
  } else {
    RCLCPP_WARN(
      this->get_logger(),
      "Subscription on '%s' reports can_loan_messages() == false! Check CycloneDDS/Iceoryx env.",
      subscription_->get_topic_name());
  }
}

void RawBayerConsumerNode::on_raw_image(const RawImageMsg & msg)
{
  const auto now = this->get_clock()->now();
  const double latency_ms = (now - rclcpp::Time(msg.stamp)).seconds() * 1000.0;

  if (last_seq_ > 0 && msg.seq > last_seq_ + 1) {
    dropped_seq_count_ += (msg.seq - last_seq_ - 1);
  }
  last_seq_ = msg.seq;
  ++received_count_;

  // Zero-copy view backed directly by Iceoryx SHM chunk (do NOT store raw_view past this callback!)
  const cv::Mat raw_view = BayerZeroCopyDecoder::wrap_raw_view(msg);
  if (raw_view.empty()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Received invalid RawBayerImage dimensions (%ux%u, size=%u).",
      msg.width, msg.height, msg.data_size);
    return;
  }

  if (debayer_center_roi_) {
    const cv::Rect center_roi(raw_view.cols / 4, raw_view.rows / 4, raw_view.cols / 2, raw_view.rows / 2);
    const cv::Mat bgr_roi = BayerZeroCopyDecoder::debayer_roi_to_bgr(
      raw_view, msg.pixel_format, center_roi);
    (void)bgr_roi;
  }

  if ((now - last_log_time_).seconds() >= 2.0) {
    RCLCPP_INFO(
      this->get_logger(),
      "Consumed seq=%llu (%ux%u, fmt=%u), transport_latency=%.3f ms, rx=%llu, seq_gaps=%llu",
      static_cast<unsigned long long>(msg.seq),
      msg.width,
      msg.height,
      msg.pixel_format,
      latency_ms,
      static_cast<unsigned long long>(received_count_),
      static_cast<unsigned long long>(dropped_seq_count_));
    last_log_time_ = now;
  }
}

}  // namespace mindvision_consumer_example

