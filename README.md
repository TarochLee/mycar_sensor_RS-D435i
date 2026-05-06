# mycar_sensor_rs_d435i

ROS 2 Humble C++ driver for Intel RealSense D435i using V4L2 for RGB/depth and Linux IIO for IMU.

## v0.6 architecture

This version moves the lifecycle state machine to `SensorMaster`.

Top-level lifecycle controlled by `SensorMaster`:

```text
Idle -> Initializing -> Publishing -> Releasing -> ErrorReconnecting
```

Each sensor task implements only its own device operations through the polymorphic `MySensor` interface:

```cpp
bool initialize();
FrameResult process();
void release();
```

Frame-level behavior during `Publishing`:

```text
ReceiveFrame -> PublishFrame
ReceiveFrame -> DropFrame
ReceiveFrame -> FatalError
```

A dropped frame is discarded and the same task continues. A fatal error or heartbeat timeout causes `SensorMaster` to release that sensor and reconnect it.

## Threads

`SensorMaster` starts three independent worker threads:

- RGB task: `/dev/video6` -> `/image/d435i/data_raw/rgb`
- Depth task: `/dev/video2` -> aligned `32FC1` meter depth -> `/image/d435i/data_raw/depth`
- IMU task: IIO accel/gyro -> `/imu/d435i/data_raw`

## Build

```bash
cd ~/workspace/ws_myplane
source /opt/ros/humble/setup.bash
colcon build --packages-select mycar_sensor_rs_d435i --cmake-clean-cache
source install/setup.bash
ros2 launch mycar_sensor_rs_d435i d435i_sensor.launch.py
```

## QoS

Publishers use `rclcpp::SensorDataQoS()` and therefore Best Effort reliability.
