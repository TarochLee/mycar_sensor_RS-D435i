#pragma once

#include <filesystem>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "mycar_sensor_rs_d435i/my_sensor.hpp"

namespace mycar_sensor_rs_d435i
{

class ImuSensor final : public MySensor
{
public:
  ImuSensor(rclcpp::Node * node, const ImuConfig & config, const HeartbeatConfig & heartbeat);
  ~ImuSensor() override = default;

protected:
  bool on_initialize() override;
  void on_release() override;
  FrameResult on_process() override;

private:
  static bool file_exists(const std::filesystem::path & path);
  static double read_double(const std::filesystem::path & path);
  static bool write_double(const std::filesystem::path & path, double value);

  ImuConfig config_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;

  std::filesystem::path accel_path_;
  std::filesystem::path gyro_path_;

  double accel_scale_{0.0};
  double accel_offset_{0.0};
  double gyro_scale_{0.0};
  double gyro_offset_{0.0};
  std::chrono::steady_clock::time_point next_publish_time_;
};

}  // namespace mycar_sensor_rs_d435i
