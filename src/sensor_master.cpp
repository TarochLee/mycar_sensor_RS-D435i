#include "mycar_sensor_rs_d435i/sensor_master.hpp"

#include <chrono>
#include <thread>
#include <utility>
#include <stdexcept>

namespace mycar_sensor_rs_d435i
{

SensorMaster::SensorMaster(rclcpp::Node * node)
: node_(node)
{
}

SensorMaster::~SensorMaster()
{
  stop();
}

void SensorMaster::add_sensor(std::unique_ptr<MySensor> sensor)
{
  if (running_.load()) {
    throw std::runtime_error("cannot add sensor after master has started");
  }
  std::lock_guard<std::mutex> lock(task_mutex_);
  tasks_.push_back(std::make_unique<Task>(std::move(sensor)));
}

void SensorMaster::start()
{
  if (running_.exchange(true)) {
    return;
  }

  std::lock_guard<std::mutex> lock(task_mutex_);
  for (auto & task : tasks_) {
    task->thread = std::thread(&SensorMaster::task_main, this, task.get());
  }
}

void SensorMaster::stop()
{
  if (!running_.exchange(false)) {
    return;
  }

  std::lock_guard<std::mutex> lock(task_mutex_);
  for (auto & task : tasks_) {
    if (task->thread.joinable()) {
      task->thread.join();
    }
    release_task(*task, true);
    set_state(*task, SensorLifecycleState::Idle);
  }
}

void SensorMaster::set_state(Task & task, SensorLifecycleState next_state)
{
  const auto old = task.state.exchange(next_state);
  if (old != next_state) {
    RCLCPP_DEBUG(
      node_->get_logger(), "[master:%s] %s -> %s",
      task.sensor->name().c_str(),
      MySensor::lifecycle_state_name(old),
      MySensor::lifecycle_state_name(next_state));
  }
}

bool SensorMaster::initialize_task(Task & task)
{
  set_state(task, SensorLifecycleState::Initializing);
  if (task.sensor->initialize()) {
    task.connected.store(true);
    set_state(task, SensorLifecycleState::Publishing);
    RCLCPP_INFO(node_->get_logger(), "[master:%s] connected", task.sensor->name().c_str());
    return true;
  }

  task.connected.store(false);
  set_state(task, SensorLifecycleState::ErrorReconnecting);
  RCLCPP_WARN_THROTTLE(
    node_->get_logger(), *node_->get_clock(), 3000,
    "[master:%s] initialization failed; retrying", task.sensor->name().c_str());
  return false;
}

void SensorMaster::release_task(Task & task, bool log_disconnect)
{
  set_state(task, SensorLifecycleState::Releasing);
  const bool was_connected = task.connected.exchange(false);
  task.sensor->release();
  if (log_disconnect && was_connected) {
    RCLCPP_WARN(node_->get_logger(), "[master:%s] disconnected", task.sensor->name().c_str());
  }
}

void SensorMaster::publishing_loop(Task & task)
{
  while (running_.load() && rclcpp::ok() && task.connected.load()) {
    FrameResult result = task.sensor->process();

    if (result.state == FrameState::PublishFrame) {
      task.sensor->mark_heartbeat();
      continue;
    }

    if (result.state == FrameState::DropFrame) {
      if (!result.message.empty()) {
        RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 2000,
          "[master:%s] frame dropped: %s", task.sensor->name().c_str(), result.message.c_str());
      }

      if (task.sensor->heartbeat_expired()) {
        RCLCPP_WARN(
          node_->get_logger(), "[master:%s] heartbeat timeout; releasing and reconnecting",
          task.sensor->name().c_str());
        release_task(task, true);
        set_state(task, SensorLifecycleState::ErrorReconnecting);
        std::this_thread::sleep_for(std::chrono::milliseconds(task.sensor->heartbeat_config().reconnect_ms));
        return;
      }
      continue;
    }

    RCLCPP_ERROR(
      node_->get_logger(), "[master:%s] fatal frame state %s: %s; releasing and reconnecting",
      task.sensor->name().c_str(),
      MySensor::frame_state_name(result.state),
      result.message.c_str());

    release_task(task, true);
    set_state(task, SensorLifecycleState::ErrorReconnecting);
    std::this_thread::sleep_for(std::chrono::milliseconds(task.sensor->heartbeat_config().reconnect_ms));
    return;
  }
}

void SensorMaster::task_main(Task * task)
{
  set_state(*task, SensorLifecycleState::Idle);

  while (running_.load() && rclcpp::ok()) {
    if (!task->connected.load()) {
      if (!initialize_task(*task)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(task->sensor->heartbeat_config().reconnect_ms));
        continue;
      }
    }

    publishing_loop(*task);
  }

  release_task(*task, false);
  set_state(*task, SensorLifecycleState::Idle);
}

}  // namespace mycar_sensor_rs_d435i
