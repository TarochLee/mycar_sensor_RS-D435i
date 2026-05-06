#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "mycar_sensor_rs_d435i/my_sensor.hpp"

namespace mycar_sensor_rs_d435i
{

class SensorMaster
{
public:
  explicit SensorMaster(rclcpp::Node * node);
  ~SensorMaster();

  SensorMaster(const SensorMaster &) = delete;
  SensorMaster & operator=(const SensorMaster &) = delete;

  void add_sensor(std::unique_ptr<MySensor> sensor);
  void start();
  void stop();

private:
  struct Task
  {
    explicit Task(std::unique_ptr<MySensor> s)
    : sensor(std::move(s)) {}

    std::unique_ptr<MySensor> sensor;
    std::thread thread;
    std::atomic<SensorLifecycleState> state{SensorLifecycleState::Idle};
    std::atomic<bool> connected{false};
  };

  void task_main(Task * task);
  void set_state(Task & task, SensorLifecycleState next_state);
  void release_task(Task & task, bool log_disconnect);
  bool initialize_task(Task & task);
  void publishing_loop(Task & task);

  rclcpp::Node * node_{nullptr};
  std::vector<std::unique_ptr<Task>> tasks_;
  std::atomic<bool> running_{false};
  std::mutex task_mutex_;
};

}  // namespace mycar_sensor_rs_d435i
