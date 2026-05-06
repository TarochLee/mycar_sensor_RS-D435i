#include "mycar_sensor_rs_d435i/depth_sensor.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>

namespace mycar_sensor_rs_d435i
{

DepthSensor::DepthSensor(
  rclcpp::Node * node,
  const DepthConfig & config,
  const DepthToColorCalibration & calibration,
  const HeartbeatConfig & heartbeat)
: MySensor(node, "depth", heartbeat), config_(config), calibration_(calibration)
{
  publisher_ = node->create_publisher<sensor_msgs::msg::Image>(config_.topic, rclcpp::SensorDataQoS());
  aligned_depth_m_.resize(static_cast<size_t>(calibration_.color.width) * calibration_.color.height, 0.0f);
  precompute_depth_rays();
}

bool DepthSensor::on_initialize()
{
  if (!device_.open_device(config_.device)) {
    RCLCPP_ERROR(logger(), "[depth] %s", device_.last_error().c_str());
    return false;
  }
  if (!device_.configure(config_.width, config_.height, fourcc_from_string(config_.pixel_format), config_.fps)) {
    RCLCPP_ERROR(logger(), "[depth] %s", device_.last_error().c_str());
    device_.close_device();
    return false;
  }
  if (!device_.start_streaming()) {
    RCLCPP_ERROR(logger(), "[depth] %s", device_.last_error().c_str());
    device_.close_device();
    return false;
  }
  RCLCPP_INFO(
    logger(), "[depth] %s %ux%u@%u '%s' aligned-to-rgb=%ux%u bytesperline=%u sizeimage=%u",
    config_.device.c_str(), config_.width, config_.height, config_.fps, config_.pixel_format.c_str(),
    calibration_.color.width, calibration_.color.height, device_.bytes_per_line(), device_.size_image());
  return true;
}

void DepthSensor::on_release()
{
  device_.close_device();
}

FrameResult DepthSensor::on_process()
{
  V4l2Frame frame;
  if (!device_.read_frame(frame, 1500)) {
    RCLCPP_WARN(logger(), "[depth] read failed: %s", device_.last_error().c_str());
    return FrameResult::dropped(device_.last_error());
  }

  const size_t min_required = static_cast<size_t>(config_.height) * config_.width * 2U;
  if (frame.bytes_used < min_required && frame.bytes_per_line < config_.width * 2U) {
    RCLCPP_WARN(
      logger(), "[depth] incomplete frame bytesused=%zu expected>=%zu bytesperline=%u sizeimage=%u",
      frame.bytes_used, min_required, frame.bytes_per_line, frame.size_image);
    device_.release_frame();
    return FrameResult::dropped("incomplete depth frame");
  }

  const bool aligned = align_depth_to_color(frame);
  device_.release_frame();
  if (!aligned) {
    return FrameResult::dropped("depth alignment failed");
  }

  sensor_msgs::msg::Image msg;
  msg.header.stamp = clock()->now();
  msg.header.frame_id = config_.frame_id;
  msg.height = calibration_.color.height;
  msg.width = calibration_.color.width;
  msg.encoding = "32FC1";
  msg.is_bigendian = false;
  msg.step = calibration_.color.width * sizeof(float);
  msg.data.resize(aligned_depth_m_.size() * sizeof(float));
  std::memcpy(msg.data.data(), aligned_depth_m_.data(), msg.data.size());

  publisher_->publish(std::move(msg));
  return FrameResult::published();
}

void DepthSensor::precompute_depth_rays()
{
  const uint32_t width = calibration_.depth.width;
  const uint32_t height = calibration_.depth.height;
  ray_x_.resize(static_cast<size_t>(width) * height);
  ray_y_.resize(static_cast<size_t>(width) * height);

  for (uint32_t v = 0; v < height; ++v) {
    for (uint32_t u = 0; u < width; ++u) {
      const size_t idx = static_cast<size_t>(v) * width + u;
      ray_x_[idx] = static_cast<float>((static_cast<double>(u) - calibration_.depth.cx) / calibration_.depth.fx);
      ray_y_[idx] = static_cast<float>((static_cast<double>(v) - calibration_.depth.cy) / calibration_.depth.fy);
    }
  }
}

bool DepthSensor::align_depth_to_color(const V4l2Frame & frame)
{
  const uint32_t dw = calibration_.depth.width;
  const uint32_t dh = calibration_.depth.height;
  const uint32_t cw = calibration_.color.width;
  const uint32_t ch = calibration_.color.height;
  const uint32_t stride = frame.bytes_per_line > 0 ? frame.bytes_per_line : dw * 2U;

  if (frame.width != dw || frame.height != dh) {
    RCLCPP_ERROR(logger(), "[depth] frame size mismatch: got %ux%u expected %ux%u", frame.width, frame.height, dw, dh);
    return false;
  }

  std::fill(aligned_depth_m_.begin(), aligned_depth_m_.end(), 0.0f);

  const auto & R = calibration_.rotation;
  const auto & t = calibration_.translation;
  const double fx_c = calibration_.color.fx;
  const double fy_c = calibration_.color.fy;
  const double cx_c = calibration_.color.cx;
  const double cy_c = calibration_.color.cy;
  const float scale = static_cast<float>(calibration_.depth_scale);

  for (uint32_t v = 0; v < dh; ++v) {
    const auto * row = reinterpret_cast<const uint16_t *>(frame.data + static_cast<size_t>(v) * stride);
    for (uint32_t u = 0; u < dw; ++u) {
      const uint16_t raw = row[u];
      if (raw == 0U) {
        continue;
      }

      const size_t didx = static_cast<size_t>(v) * dw + u;
      const float zd = static_cast<float>(raw) * scale;
      if (zd < config_.min_depth_m || zd > config_.max_depth_m) {
        continue;
      }

      const double xd = static_cast<double>(ray_x_[didx]) * zd;
      const double yd = static_cast<double>(ray_y_[didx]) * zd;

      const double xc = R[0] * xd + R[1] * yd + R[2] * zd + t[0];
      const double yc = R[3] * xd + R[4] * yd + R[5] * zd + t[1];
      const double zc = R[6] * xd + R[7] * yd + R[8] * zd + t[2];
      if (zc <= 0.0) {
        continue;
      }

      const int uc = static_cast<int>(std::lround(fx_c * xc / zc + cx_c));
      const int vc = static_cast<int>(std::lround(fy_c * yc / zc + cy_c));
      if (uc < 0 || vc < 0 || uc >= static_cast<int>(cw) || vc >= static_cast<int>(ch)) {
        continue;
      }

      const size_t cidx = static_cast<size_t>(vc) * cw + static_cast<size_t>(uc);
      const float zcf = static_cast<float>(zc);
      float & current = aligned_depth_m_[cidx];
      if (current == 0.0f || zcf < current) {
        current = zcf;
      }
    }
  }

  return true;
}

}  // namespace mycar_sensor_rs_d435i
