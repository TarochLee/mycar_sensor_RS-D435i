# mycar_sensor_rs_d435i

基于 ROS 2 Humble 的 Intel RealSense D435i C++ 驱动，使用 V4L2 获取 RGB/深度图像，使用 Linux IIO 获取 IMU 数据。

## v1.0 架构

此版本将生命周期状态机移至 `SensorMaster`。

顶层生命周期由 `SensorMaster` 控制：

```text
Idle -> Initializing -> Publishing -> Releasing -> ErrorReconnecting
```

每个传感器任务通过多态接口 `MySensor` 仅实现自己的设备操作：

```cpp
bool initialize();
FrameResult process();
void release();
```

`Publishing` 状态下的帧级行为：

```text
ReceiveFrame -> PublishFrame
ReceiveFrame -> DropFrame
ReceiveFrame -> FatalError
```

丢弃的帧会被扔掉，同一任务继续运行。若发生致命错误或心跳超时，`SensorMaster` 会释放该传感器并重新连接。

## 线程

`SensorMaster` 启动三个独立的工作线程：

- RGB 任务：`/dev/video6` -> `/image/d435i/data_raw/rgb`
- 深度任务：`/dev/video2` -> 对齐的 `32FC1` 米制深度 -> `/image/d435i/data_raw/depth`
- IMU 任务：IIO 加速度计/陀螺仪 -> `/imu/d435i/data_raw`

## 构建

```bash
cd ~/workspace/ws_myplane
source /opt/ros/humble/setup.bash
colcon build --packages-select mycar_sensor_rs_d435i --cmake-clean-cache
source install/setup.bash
ros2 launch mycar_sensor_rs_d435i d435i_sensor.launch.py
```

## QoS

发布者使用 `rclcpp::SensorDataQoS()`，因此采用 Best Effort 可靠性策略。
