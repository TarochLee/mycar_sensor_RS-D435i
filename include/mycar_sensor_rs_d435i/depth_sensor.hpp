#pragma once

#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "mycar_sensor_rs_d435i/my_sensor.hpp"
#include "mycar_sensor_rs_d435i/v4l2_device.hpp"

namespace mycar_sensor_rs_d435i
{

class DepthSensor final : public MySensor
{
public:
  DepthSensor(
    rclcpp::Node * node,
    const DepthConfig & config,
    const DepthToColorCalibration & calibration,
    const HeartbeatConfig & heartbeat);
  ~DepthSensor() override = default;

protected:
  bool on_initialize() override;
  void on_release() override;
  FrameResult on_process() override;

private:
  void precompute_depth_rays();
  bool align_depth_to_color(const V4l2Frame & frame);

  DepthConfig config_;
  DepthToColorCalibration calibration_;
  V4l2Device device_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;

  std::vector<float> ray_x_;
  std::vector<float> ray_y_;
  std::vector<float> aligned_depth_m_;
};

}  // namespace mycar_sensor_rs_d435i
