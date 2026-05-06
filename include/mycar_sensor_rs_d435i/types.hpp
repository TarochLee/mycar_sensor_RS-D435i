#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace mycar_sensor_rs_d435i
{

struct HeartbeatConfig
{
  int timeout_ms{1500};
  int reconnect_ms{1000};
};

struct RgbConfig
{
  std::string device{"/dev/video6"};
  std::string topic{"/image/d435i/data_raw/rgb"};
  std::string frame_id{"d435i_color_optical_frame"};
  uint32_t width{1280};
  uint32_t height{720};
  uint32_t fps{30};
  std::string pixel_format{"YUYV"};
};

struct DepthConfig
{
  std::string device{"/dev/video2"};
  std::string topic{"/image/d435i/data_raw/depth"};
  std::string frame_id{"d435i_color_optical_frame"};
  uint32_t width{1280};
  uint32_t height{720};
  uint32_t fps{30};
  std::string pixel_format{"Z16 "};
  float min_depth_m{0.10f};
  float max_depth_m{10.0f};
};

struct ImuConfig
{
  std::string accel_device{"/sys/bus/iio/devices/iio:device0"};
  std::string gyro_device{"/sys/bus/iio/devices/iio:device1"};
  std::string topic{"/imu/d435i/data_raw"};
  std::string frame_id{"d435i_imu_link"};
  double frequency_hz{100.0};
};

struct CameraIntrinsics
{
  uint32_t width{0};
  uint32_t height{0};
  double fx{0.0};
  double fy{0.0};
  double cx{0.0};
  double cy{0.0};
};

struct DepthToColorCalibration
{
  CameraIntrinsics depth;
  CameraIntrinsics color;
  std::array<double, 9> rotation{};      // row-major depth -> color
  std::array<double, 3> translation{};   // meters, depth -> color
  double depth_scale{0.001};             // Z16 raw -> meters
};

inline uint32_t fourcc_from_string(const std::string & s)
{
  const char c0 = s.size() > 0 ? s[0] : ' ';
  const char c1 = s.size() > 1 ? s[1] : ' ';
  const char c2 = s.size() > 2 ? s[2] : ' ';
  const char c3 = s.size() > 3 ? s[3] : ' ';
  return static_cast<uint32_t>(c0) |
         (static_cast<uint32_t>(c1) << 8) |
         (static_cast<uint32_t>(c2) << 16) |
         (static_cast<uint32_t>(c3) << 24);
}

}  // namespace mycar_sensor_rs_d435i
