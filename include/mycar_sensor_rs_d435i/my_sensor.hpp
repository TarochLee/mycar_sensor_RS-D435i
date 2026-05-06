#pragma once

#include <chrono>
#include <mutex>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>

#include "mycar_sensor_rs_d435i/types.hpp"

namespace mycar_sensor_rs_d435i
{

enum class SensorLifecycleState
{
  Idle,
  Initializing,
  Publishing,
  Releasing,
  ErrorReconnecting
};

enum class FrameState
{
  ReceiveFrame,
  PublishFrame,
  DropFrame,
  FatalError
};

struct FrameResult
{
  FrameState state{FrameState::DropFrame};
  std::string message;

  static FrameResult published()
  {
    return {FrameState::PublishFrame, {}};
  }

  static FrameResult dropped(std::string reason)
  {
    return {FrameState::DropFrame, std::move(reason)};
  }

  static FrameResult fatal(std::string reason)
  {
    return {FrameState::FatalError, std::move(reason)};
  }
};

class MySensor
{
public:
  MySensor(rclcpp::Node * node, std::string name, HeartbeatConfig heartbeat);
  virtual ~MySensor();

  MySensor(const MySensor &) = delete;
  MySensor & operator=(const MySensor &) = delete;

  bool initialize();
  void release();
  FrameResult process();

  const std::string & name() const;
  const HeartbeatConfig & heartbeat_config() const;
  std::chrono::steady_clock::time_point last_heartbeat() const;
  bool heartbeat_expired() const;
  void mark_heartbeat();

  rclcpp::Logger logger() const;
  rclcpp::Clock::SharedPtr clock() const;
  rclcpp::Node * node() const;

  static const char * lifecycle_state_name(SensorLifecycleState state);
  static const char * frame_state_name(FrameState state);

protected:
  virtual bool on_initialize() = 0;
  virtual void on_release() = 0;
  virtual FrameResult on_process() = 0;

private:
  rclcpp::Node * node_{nullptr};
  std::string name_;
  HeartbeatConfig heartbeat_;

  mutable std::mutex heartbeat_mutex_;
  std::chrono::steady_clock::time_point last_heartbeat_;
};

}  // namespace mycar_sensor_rs_d435i
