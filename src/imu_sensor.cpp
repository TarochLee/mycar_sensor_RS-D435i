#include "mycar_sensor_rs_d435i/imu_sensor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <thread>
#include <stdexcept>

namespace fs = std::filesystem;

namespace mycar_sensor_rs_d435i
{

ImuSensor::ImuSensor(rclcpp::Node * node, const ImuConfig & config, const HeartbeatConfig & heartbeat)
: MySensor(node, "imu", heartbeat), config_(config),
  accel_path_(config.accel_device), gyro_path_(config.gyro_device)
{
  publisher_ = node->create_publisher<sensor_msgs::msg::Imu>(config_.topic, rclcpp::SensorDataQoS());
  next_publish_time_ = std::chrono::steady_clock::now();
}

bool ImuSensor::on_initialize()
{
  const fs::path accel_scale = accel_path_ / "in_accel_scale";
  const fs::path accel_offset = accel_path_ / "in_accel_offset";
  const fs::path gyro_scale = gyro_path_ / "in_anglvel_scale";
  const fs::path gyro_offset = gyro_path_ / "in_anglvel_offset";

  const fs::path accel_freq = accel_path_ / "in_accel_sampling_frequency";
  const fs::path gyro_freq = gyro_path_ / "in_anglvel_sampling_frequency";

  const fs::path accel_x = accel_path_ / "in_accel_x_raw";
  const fs::path gyro_x = gyro_path_ / "in_anglvel_x_raw";

  if (!file_exists(accel_x) || !file_exists(gyro_x) || !file_exists(accel_scale) || !file_exists(gyro_scale)) {
    RCLCPP_ERROR(logger(), "[imu] IIO files missing: accel=%s gyro=%s", accel_path_.c_str(), gyro_path_.c_str());
    return false;
  }

  if (file_exists(accel_freq)) {
    write_double(accel_freq, config_.frequency_hz);
  }
  if (file_exists(gyro_freq)) {
    write_double(gyro_freq, config_.frequency_hz);
  }

  accel_scale_ = read_double(accel_scale);
  accel_offset_ = file_exists(accel_offset) ? read_double(accel_offset) : 0.0;
  gyro_scale_ = read_double(gyro_scale);
  gyro_offset_ = file_exists(gyro_offset) ? read_double(gyro_offset) : 0.0;

  const double actual_accel_hz = file_exists(accel_freq) ? read_double(accel_freq) : config_.frequency_hz;
  const double actual_gyro_hz = file_exists(gyro_freq) ? read_double(gyro_freq) : config_.frequency_hz;

  next_publish_time_ = std::chrono::steady_clock::now();

  RCLCPP_INFO(
    logger(), "[imu] accel=%s gyro=%s requested=%.3fHz actual_accel=%.3fHz actual_gyro=%.3fHz",
    accel_path_.c_str(), gyro_path_.c_str(), config_.frequency_hz, actual_accel_hz, actual_gyro_hz);
  return true;
}

void ImuSensor::on_release()
{
  // sysfs / IIO does not need explicit shutdown.
}

FrameResult ImuSensor::on_process()
{
  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, config_.frequency_hz));
  const auto now = std::chrono::steady_clock::now();
  if (now < next_publish_time_) {
    std::this_thread::sleep_until(next_publish_time_);
  }
  next_publish_time_ = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);

  const double ax = (read_double(accel_path_ / "in_accel_x_raw") + accel_offset_) * accel_scale_;
  const double ay = (read_double(accel_path_ / "in_accel_y_raw") + accel_offset_) * accel_scale_;
  const double az = (read_double(accel_path_ / "in_accel_z_raw") + accel_offset_) * accel_scale_;

  const double gx = (read_double(gyro_path_ / "in_anglvel_x_raw") + gyro_offset_) * gyro_scale_;
  const double gy = (read_double(gyro_path_ / "in_anglvel_y_raw") + gyro_offset_) * gyro_scale_;
  const double gz = (read_double(gyro_path_ / "in_anglvel_z_raw") + gyro_offset_) * gyro_scale_;

  sensor_msgs::msg::Imu msg;
  msg.header.stamp = clock()->now();
  msg.header.frame_id = config_.frame_id;

  msg.orientation_covariance[0] = -1.0;

  msg.angular_velocity.x = gx;
  msg.angular_velocity.y = gy;
  msg.angular_velocity.z = gz;
  msg.angular_velocity_covariance[0] = 1e-5;
  msg.angular_velocity_covariance[4] = 1e-5;
  msg.angular_velocity_covariance[8] = 1e-5;

  msg.linear_acceleration.x = ax;
  msg.linear_acceleration.y = ay;
  msg.linear_acceleration.z = az;
  msg.linear_acceleration_covariance[0] = 1e-3;
  msg.linear_acceleration_covariance[4] = 1e-3;
  msg.linear_acceleration_covariance[8] = 1e-3;

  publisher_->publish(std::move(msg));
  return FrameResult::published();
}

bool ImuSensor::file_exists(const fs::path & path)
{
  return fs::exists(path) && fs::is_regular_file(path);
}

double ImuSensor::read_double(const fs::path & path)
{
  std::ifstream in(path);
  if (!in.good()) {
    throw std::runtime_error("failed to read " + path.string());
  }
  double value = 0.0;
  in >> value;
  return value;
}

bool ImuSensor::write_double(const fs::path & path, double value)
{
  std::ofstream out(path);
  if (!out.good()) {
    return false;
  }
  out << std::fixed << std::setprecision(6) << value;
  return out.good();
}

}  // namespace mycar_sensor_rs_d435i
