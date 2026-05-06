#include "mycar_sensor_rs_d435i/rgb_sensor.hpp"

#include <algorithm>
#include <cstring>
#include <sstream>

namespace mycar_sensor_rs_d435i
{

RgbSensor::RgbSensor(rclcpp::Node * node, const RgbConfig & config, const HeartbeatConfig & heartbeat)
: MySensor(node, "rgb", heartbeat), config_(config)
{
  publisher_ = node->create_publisher<sensor_msgs::msg::Image>(config_.topic, rclcpp::SensorDataQoS());
  rgb_buffer_.resize(static_cast<size_t>(config_.width) * config_.height * 3U);
}

bool RgbSensor::on_initialize()
{
  if (!device_.open_device(config_.device)) {
    RCLCPP_ERROR(logger(), "[rgb] %s", device_.last_error().c_str());
    return false;
  }
  if (!device_.configure(config_.width, config_.height, fourcc_from_string(config_.pixel_format), config_.fps)) {
    RCLCPP_ERROR(logger(), "[rgb] %s", device_.last_error().c_str());
    device_.close_device();
    return false;
  }
  if (!device_.start_streaming()) {
    RCLCPP_ERROR(logger(), "[rgb] %s", device_.last_error().c_str());
    device_.close_device();
    return false;
  }
  RCLCPP_INFO(
    logger(), "[rgb] %s %ux%u@%u %s bytesperline=%u sizeimage=%u",
    config_.device.c_str(), config_.width, config_.height, config_.fps, config_.pixel_format.c_str(),
    device_.bytes_per_line(), device_.size_image());
  return true;
}

void RgbSensor::on_release()
{
  device_.close_device();
}

FrameResult RgbSensor::on_process()
{
  V4l2Frame frame;
  if (!device_.read_frame(frame, 1500)) {
    RCLCPP_WARN(logger(), "[rgb] read failed: %s", device_.last_error().c_str());
    return FrameResult::dropped(device_.last_error());
  }

  const size_t min_required = static_cast<size_t>(config_.height) * config_.width * 2U;
  if (frame.bytes_used < min_required && frame.bytes_per_line < config_.width * 2U) {
    std::ostringstream oss;
    oss << "incomplete frame bytesused=" << frame.bytes_used << " expected>=" << min_required
        << " bytesperline=" << frame.bytes_per_line << " sizeimage=" << frame.size_image;
    RCLCPP_WARN(logger(), "[rgb] %s", oss.str().c_str());
    device_.release_frame();
    return FrameResult::dropped(oss.str());
  }

  yuyv_to_rgb8(frame, rgb_buffer_);
  device_.release_frame();

  sensor_msgs::msg::Image msg;
  msg.header.stamp = clock()->now();
  msg.header.frame_id = config_.frame_id;
  msg.height = config_.height;
  msg.width = config_.width;
  msg.encoding = "rgb8";
  msg.is_bigendian = false;
  msg.step = config_.width * 3U;
  msg.data = rgb_buffer_;

  publisher_->publish(std::move(msg));
  return FrameResult::published();
}

uint8_t RgbSensor::clamp_to_u8(int v)
{
  return static_cast<uint8_t>(std::max(0, std::min(255, v)));
}

void RgbSensor::yuyv_to_rgb8(const V4l2Frame & frame, std::vector<uint8_t> & out_rgb)
{
  const uint32_t width = frame.width;
  const uint32_t height = frame.height;
  const uint32_t stride = frame.bytes_per_line > 0 ? frame.bytes_per_line : width * 2U;
  out_rgb.resize(static_cast<size_t>(width) * height * 3U);

  for (uint32_t y = 0; y < height; ++y) {
    const uint8_t * src = frame.data + static_cast<size_t>(y) * stride;
    uint8_t * dst = out_rgb.data() + static_cast<size_t>(y) * width * 3U;
    for (uint32_t x = 0; x + 1 < width; x += 2) {
      const int y0 = src[0];
      const int u = src[1] - 128;
      const int y1 = src[2];
      const int v = src[3] - 128;

      const int c0 = 298 * (y0 - 16);
      const int c1 = 298 * (y1 - 16);
      const int r_add = 409 * v + 128;
      const int g_add = -100 * u - 208 * v + 128;
      const int b_add = 516 * u + 128;

      dst[0] = clamp_to_u8((c0 + r_add) >> 8);
      dst[1] = clamp_to_u8((c0 + g_add) >> 8);
      dst[2] = clamp_to_u8((c0 + b_add) >> 8);
      dst[3] = clamp_to_u8((c1 + r_add) >> 8);
      dst[4] = clamp_to_u8((c1 + g_add) >> 8);
      dst[5] = clamp_to_u8((c1 + b_add) >> 8);

      src += 4;
      dst += 6;
    }
  }
}

}  // namespace mycar_sensor_rs_d435i
