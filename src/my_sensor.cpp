#include "mycar_sensor_rs_d435i/my_sensor.hpp"

#include <chrono>
#include <exception>
#include <utility>

namespace mycar_sensor_rs_d435i
{

MySensor::MySensor(rclcpp::Node * node, std::string name, HeartbeatConfig heartbeat)
: node_(node), name_(std::move(name)), heartbeat_(heartbeat)
{
  last_heartbeat_ = std::chrono::steady_clock::now();
}

MySensor::~MySensor()
{
  try {
    release();
  } catch (...) {
  }
}

bool MySensor::initialize()
{
  try {
    const bool ok = on_initialize();
    if (ok) {
      mark_heartbeat();
    }
    return ok;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "[%s] initialize exception: %s", name_.c_str(), e.what());
    return false;
  } catch (...) {
    RCLCPP_ERROR(logger(), "[%s] initialize unknown exception", name_.c_str());
    return false;
  }
}

void MySensor::release()
{
  try {
    on_release();
  } catch (const std::exception & e) {
    RCLCPP_WARN(logger(), "[%s] release exception: %s", name_.c_str(), e.what());
  } catch (...) {
    RCLCPP_WARN(logger(), "[%s] release unknown exception", name_.c_str());
  }
}

FrameResult MySensor::process()
{
  try {
    return on_process();
  } catch (const std::exception & e) {
    return FrameResult::fatal(std::string("process exception: ") + e.what());
  } catch (...) {
    return FrameResult::fatal("unknown process exception");
  }
}

const std::string & MySensor::name() const
{
  return name_;
}

const HeartbeatConfig & MySensor::heartbeat_config() const
{
  return heartbeat_;
}

std::chrono::steady_clock::time_point MySensor::last_heartbeat() const
{
  std::lock_guard<std::mutex> lock(heartbeat_mutex_);
  return last_heartbeat_;
}

void MySensor::mark_heartbeat()
{
  std::lock_guard<std::mutex> lock(heartbeat_mutex_);
  last_heartbeat_ = std::chrono::steady_clock::now();
}

bool MySensor::heartbeat_expired() const
{
  const auto now = std::chrono::steady_clock::now();
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_heartbeat()).count();
  return elapsed > heartbeat_.timeout_ms;
}

rclcpp::Logger MySensor::logger() const
{
  return node_->get_logger();
}

rclcpp::Clock::SharedPtr MySensor::clock() const
{
  return node_->get_clock();
}

rclcpp::Node * MySensor::node() const
{
  return node_;
}

const char * MySensor::lifecycle_state_name(SensorLifecycleState state)
{
  switch (state) {
    case SensorLifecycleState::Idle: return "Idle";
    case SensorLifecycleState::Initializing: return "Initializing";
    case SensorLifecycleState::Publishing: return "Publishing";
    case SensorLifecycleState::Releasing: return "Releasing";
    case SensorLifecycleState::ErrorReconnecting: return "ErrorReconnecting";
  }
  return "Unknown";
}

const char * MySensor::frame_state_name(FrameState state)
{
  switch (state) {
    case FrameState::ReceiveFrame: return "ReceiveFrame";
    case FrameState::PublishFrame: return "PublishFrame";
    case FrameState::DropFrame: return "DropFrame";
    case FrameState::FatalError: return "FatalError";
  }
  return "Unknown";
}

}  // namespace mycar_sensor_rs_d435i
