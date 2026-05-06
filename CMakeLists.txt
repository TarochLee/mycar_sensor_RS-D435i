cmake_minimum_required(VERSION 3.8)
project(mycar_sensor_rs_d435i)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rcutils REQUIRED)
find_package(OpenMP)

include_directories(include)

add_executable(d435i_sensor_node
  src/d435i_sensor_node.cpp
  src/my_sensor.cpp
  src/sensor_master.cpp
  src/v4l2_device.cpp
  src/rgb_sensor.cpp
  src/depth_sensor.cpp
  src/imu_sensor.cpp
)

ament_target_dependencies(d435i_sensor_node
  rclcpp
  sensor_msgs
  std_msgs
  builtin_interfaces
  rcutils
)

if(OpenMP_CXX_FOUND)
  target_link_libraries(d435i_sensor_node OpenMP::OpenMP_CXX)
  target_compile_definitions(d435i_sensor_node PRIVATE MYCAR_SENSOR_HAS_OPENMP=1)
endif()

target_compile_features(d435i_sensor_node PUBLIC cxx_std_17)

install(TARGETS d435i_sensor_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
