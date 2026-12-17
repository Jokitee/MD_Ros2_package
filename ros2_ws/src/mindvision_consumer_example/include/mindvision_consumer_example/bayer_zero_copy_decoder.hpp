#pragma once

#include <cstdint>
#include <opencv2/core.hpp>

#include "mindvision_msgs/msg/raw_bayer_image.hpp"

namespace mindvision_consumer_example
{

/**
 * @brief Pure zero-copy OpenCV wrapper/decoder for RawBayerImage.
 *
 * Sole responsibility: construct a non-owning cv::Mat view over Iceoryx SHM payload
 * and perform optional ROI-first Bayer-to-BGR conversion.
 */
class BayerZeroCopyDecoder
{
public:
  using RawImageMsg = mindvision_msgs::msg::RawBayerImage;

  /// Returns a non-owning CV_8UC1 view into msg.data; valid ONLY during the subscription callback!
  static cv::Mat wrap_raw_view(const RawImageMsg & msg);

  /// Crops ROI on raw Bayer (aligning coordinates to even offsets for 2x2 CFA integrity) and debayers to BGR.
  static cv::Mat debayer_roi_to_bgr(
    const cv::Mat & raw_view,
    uint8_t pixel_format,
    const cv::Rect & roi);
};

}  // namespace mindvision_consumer_example

