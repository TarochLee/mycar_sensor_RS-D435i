#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "mycar_sensor_rs_d435i/depth_sensor.hpp"
#include "mycar_sensor_rs_d435i/imu_sensor.hpp"
#include "mycar_sensor_rs_d435i/rgb_sensor.hpp"
#include "mycar_sensor_rs_d435i/sensor_master.hpp"
#include "mycar_sensor_rs_d435i/types.hpp"

namespace mycar_sensor_rs_d435i
{

class D435iSensorNode final : public rclcpp::Node
{
public:
  D435iSensorNode()
  : Node("d435i_sensor_node")
  {
    declare_all_parameters();

    const HeartbeatConfig heartbeat = read_heartbeat_config();
    const RgbConfig rgb = read_rgb_config();
    const DepthConfig depth = read_depth_config();
    const ImuConfig imu = read_imu_config();
    const DepthToColorCalibration calibration = read_calibration();

    master_ = std::make_unique<SensorMaster>(this);
    master_->add_sensor(std::make_unique<RgbSensor>(this, rgb, heartbeat));
    master_->add_sensor(std::make_unique<DepthSensor>(this, depth, calibration, heartbeat));
    master_->add_sensor(std::make_unique<ImuSensor>(this, imu, heartbeat));

    RCLCPP_INFO(get_logger(), "D435i sensor node constructed with Master lifecycle controller");
    RCLCPP_INFO(get_logger(), "RGB task: %s %ux%u @ %u Hz -> %s", rgb.device.c_str(), rgb.width, rgb.height, rgb.fps, rgb.topic.c_str());
    RCLCPP_INFO(get_logger(), "Depth task: %s %ux%u @ %u Hz -> %s, aligned to RGB, unit=m", depth.device.c_str(), depth.width, depth.height, depth.fps, depth.topic.c_str());
    RCLCPP_INFO(get_logger(), "IMU task: accel=%s gyro=%s @ %.1f Hz -> %s", imu.accel_device.c_str(), imu.gyro_device.c_str(), imu.frequency_hz, imu.topic.c_str());

    master_->start();
  }

  ~D435iSensorNode() override
  {
    RCLCPP_INFO(get_logger(), "D435i sensor node shutting down");
    if (master_) {
      master_->stop();
    }
  }

private:
  void declare_all_parameters()
  {
    declare_parameter("heartbeat.timeout_ms", 1500);
    declare_parameter("heartbeat.reconnect_ms", 1000);

    declare_parameter("rgb.device", "/dev/video6");
    declare_parameter("rgb.topic", "/image/d435i/data_raw/rgb");
    declare_parameter("rgb.frame_id", "d435i_color_optical_frame");
    declare_parameter("rgb.width", 1280);
    declare_parameter("rgb.height", 720);
    declare_parameter("rgb.fps", 30);
    declare_parameter("rgb.pixel_format", "YUYV");

    declare_parameter("depth.device", "/dev/video2");
    declare_parameter("depth.topic", "/image/d435i/data_raw/depth");
    declare_parameter("depth.frame_id", "d435i_color_optical_frame");
    declare_parameter("depth.width", 1280);
    declare_parameter("depth.height", 720);
    declare_parameter("depth.fps", 30);
    declare_parameter("depth.pixel_format", "Z16 ");
    declare_parameter("depth.min_depth_m", 0.10);
    declare_parameter("depth.max_depth_m", 10.0);

    declare_parameter("imu.accel_device", "/sys/bus/iio/devices/iio:device0");
    declare_parameter("imu.gyro_device", "/sys/bus/iio/devices/iio:device1");
    declare_parameter("imu.topic", "/imu/d435i/data_raw");
    declare_parameter("imu.frame_id", "d435i_imu_link");
    declare_parameter("imu.frequency_hz", 100.0);

    declare_parameter("calibration.depth.width", 1280);
    declare_parameter("calibration.depth.height", 720);
    declare_parameter("calibration.depth.fx", 631.905700683594);
    declare_parameter("calibration.depth.fy", 631.905700683594);
    declare_parameter("calibration.depth.cx", 638.511169433594);
    declare_parameter("calibration.depth.cy", 362.122192382812);

    declare_parameter("calibration.color.width", 1280);
    declare_parameter("calibration.color.height", 720);
    declare_parameter("calibration.color.fx", 916.607543945312);
    declare_parameter("calibration.color.fy", 916.845031738281);
    declare_parameter("calibration.color.cx", 643.540283203125);
    declare_parameter("calibration.color.cy", 375.939331054688);

    declare_parameter("calibration.depth_scale", 0.001);
    declare_parameter("calibration.depth_to_color.rotation", std::vector<double>{
      0.999982, 0.00575058, -0.00158217,
      -0.00574902, 0.999983, 0.00098974,
      0.00158783, -0.000980627, 0.999998});
    declare_parameter("calibration.depth_to_color.translation", std::vector<double>{
      0.0146823767572641, 0.000169341394212097, 0.00056719285203144});
  }

  HeartbeatConfig read_heartbeat_config()
  {
    HeartbeatConfig cfg;
    cfg.timeout_ms = get_parameter("heartbeat.timeout_ms").as_int();
    cfg.reconnect_ms = get_parameter("heartbeat.reconnect_ms").as_int();
    return cfg;
  }

  RgbConfig read_rgb_config()
  {
    RgbConfig cfg;
    cfg.device = get_parameter("rgb.device").as_string();
    cfg.topic = get_parameter("rgb.topic").as_string();
    cfg.frame_id = get_parameter("rgb.frame_id").as_string();
    cfg.width = static_cast<uint32_t>(get_parameter("rgb.width").as_int());
    cfg.height = static_cast<uint32_t>(get_parameter("rgb.height").as_int());
    cfg.fps = static_cast<uint32_t>(get_parameter("rgb.fps").as_int());
    cfg.pixel_format = get_parameter("rgb.pixel_format").as_string();
    return cfg;
  }

  DepthConfig read_depth_config()
  {
    DepthConfig cfg;
    cfg.device = get_parameter("depth.device").as_string();
    cfg.topic = get_parameter("depth.topic").as_string();
    cfg.frame_id = get_parameter("depth.frame_id").as_string();
    cfg.width = static_cast<uint32_t>(get_parameter("depth.width").as_int());
    cfg.height = static_cast<uint32_t>(get_parameter("depth.height").as_int());
    cfg.fps = static_cast<uint32_t>(get_parameter("depth.fps").as_int());
    cfg.pixel_format = get_parameter("depth.pixel_format").as_string();
    cfg.min_depth_m = static_cast<float>(get_parameter("depth.min_depth_m").as_double());
    cfg.max_depth_m = static_cast<float>(get_parameter("depth.max_depth_m").as_double());
    return cfg;
  }

  ImuConfig read_imu_config()
  {
    ImuConfig cfg;
    cfg.accel_device = get_parameter("imu.accel_device").as_string();
    cfg.gyro_device = get_parameter("imu.gyro_device").as_string();
    cfg.topic = get_parameter("imu.topic").as_string();
    cfg.frame_id = get_parameter("imu.frame_id").as_string();
    cfg.frequency_hz = get_parameter("imu.frequency_hz").as_double();
    return cfg;
  }

  DepthToColorCalibration read_calibration()
  {
    DepthToColorCalibration c;
    c.depth.width = static_cast<uint32_t>(get_parameter("calibration.depth.width").as_int());
    c.depth.height = static_cast<uint32_t>(get_parameter("calibration.depth.height").as_int());
    c.depth.fx = get_parameter("calibration.depth.fx").as_double();
    c.depth.fy = get_parameter("calibration.depth.fy").as_double();
    c.depth.cx = get_parameter("calibration.depth.cx").as_double();
    c.depth.cy = get_parameter("calibration.depth.cy").as_double();

    c.color.width = static_cast<uint32_t>(get_parameter("calibration.color.width").as_int());
    c.color.height = static_cast<uint32_t>(get_parameter("calibration.color.height").as_int());
    c.color.fx = get_parameter("calibration.color.fx").as_double();
    c.color.fy = get_parameter("calibration.color.fy").as_double();
    c.color.cx = get_parameter("calibration.color.cx").as_double();
    c.color.cy = get_parameter("calibration.color.cy").as_double();
    c.depth_scale = get_parameter("calibration.depth_scale").as_double();

    const auto r = get_parameter("calibration.depth_to_color.rotation").as_double_array();
    const auto t = get_parameter("calibration.depth_to_color.translation").as_double_array();
    if (r.size() != 9 || t.size() != 3) {
      throw std::runtime_error("calibration extrinsic parameter size invalid");
    }
    for (size_t i = 0; i < 9; ++i) {
      c.rotation[i] = r[i];
    }
    for (size_t i = 0; i < 3; ++i) {
      c.translation[i] = t[i];
    }
    return c;
  }

  std::unique_ptr<SensorMaster> master_;
};

}  // namespace mycar_sensor_rs_d435i

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mycar_sensor_rs_d435i::D435iSensorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
