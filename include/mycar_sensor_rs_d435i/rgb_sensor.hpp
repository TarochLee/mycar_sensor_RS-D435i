#pragma once

#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "mycar_sensor_rs_d435i/my_sensor.hpp"
#include "mycar_sensor_rs_d435i/v4l2_device.hpp"

namespace mycar_sensor_rs_d435i
{

class RgbSensor final : public MySensor
{
public:
  RgbSensor(rclcpp::Node * node, const RgbConfig & config, const HeartbeatConfig & heartbeat);
  ~RgbSensor() override = default;

protected:
  bool on_initialize() override;
  void on_release() override;
  FrameResult on_process() override;

private:
  static void yuyv_to_rgb8(const V4l2Frame & frame, std::vector<uint8_t> & out_rgb);
  static uint8_t clamp_to_u8(int v);

  RgbConfig config_;
  V4l2Device device_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  std::vector<uint8_t> rgb_buffer_;
};

}  // namespace mycar_sensor_rs_d435i
