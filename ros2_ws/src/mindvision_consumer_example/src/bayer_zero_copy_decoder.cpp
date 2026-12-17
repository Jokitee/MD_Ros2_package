#include "mindvision_consumer_example/bayer_zero_copy_decoder.hpp"

#include <algorithm>
#include <opencv2/imgproc.hpp>

namespace mindvision_consumer_example
{

namespace
{

int map_bayer_to_opencv_code(uint8_t pixel_format) noexcept
{
  using Msg = BayerZeroCopyDecoder::RawImageMsg;
  // Note: OpenCV's legacy 2-letter Bayer enum names are inverted relative to top-left 2x2 CFA names:
  //   RGGB -> COLOR_BayerBG2BGR, BGGR -> COLOR_BayerRG2BGR,
  //   GRBG -> COLOR_BayerGB2BGR, GBRG -> COLOR_BayerGR2BGR.
  switch (pixel_format) {
    case Msg::PIXEL_FORMAT_BAYRG8:
      return cv::COLOR_BayerBG2BGR;
    case Msg::PIXEL_FORMAT_BAYBG8:
      return cv::COLOR_BayerRG2BGR;
    case Msg::PIXEL_FORMAT_BAYGR8:
      return cv::COLOR_BayerGB2BGR;
    case Msg::PIXEL_FORMAT_BAYGB8:
      return cv::COLOR_BayerGR2BGR;
    default:
      return -1;
  }
}

}  // namespace

cv::Mat BayerZeroCopyDecoder::wrap_raw_view(const RawImageMsg & msg)
{
  if (msg.width == 0 || msg.height == 0 || msg.step < msg.width) {
    return {};
  }

  const uint64_t required_bytes = static_cast<uint64_t>(msg.step) * msg.height;
  if (required_bytes > msg.data_size || msg.data_size > msg.data.size()) {
    return {};
  }

  // Zero-copy non-owning view directly backed by the loaned Iceoryx shared-memory chunk.
  return cv::Mat(
    static_cast<int>(msg.height),
    static_cast<int>(msg.width),
    CV_8UC1,
    const_cast<uint8_t *>(msg.data.data()),
    static_cast<std::size_t>(msg.step));
}

cv::Mat BayerZeroCopyDecoder::debayer_roi_to_bgr(
  const cv::Mat & raw_view,
  uint8_t pixel_format,
  const cv::Rect & roi)
{
  if (raw_view.empty()) {
    return {};
  }

  cv::Rect bounded = roi & cv::Rect(0, 0, raw_view.cols, raw_view.rows);
  if (bounded.width <= 1 || bounded.height <= 1) {
    return {};
  }

  // Align x, y, width, height to multiples of 2 so the 2x2 Bayer CFA pattern phase is preserved.
  bounded.x &= ~1;
  bounded.y &= ~1;
  bounded.width &= ~1;
  bounded.height &= ~1;
  bounded = bounded & cv::Rect(0, 0, raw_view.cols, raw_view.rows);
  if (bounded.width <= 0 || bounded.height <= 0) {
    return {};
  }

  const cv::Mat roi_raw = raw_view(bounded);
  cv::Mat bgr;

  if (pixel_format == RawImageMsg::PIXEL_FORMAT_MONO8) {
    cv::cvtColor(roi_raw, bgr, cv::COLOR_GRAY2BGR);
    return bgr;
  }

  const int code = map_bayer_to_opencv_code(pixel_format);
  if (code < 0) {
    return {};
  }

  cv::cvtColor(roi_raw, bgr, code);
  return bgr;
}

}  // namespace mindvision_consumer_example

