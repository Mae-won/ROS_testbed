
cmake_minimum_required(VERSION 3.8)
project(mobility_sensor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# systemd
find_package(PkgConfig REQUIRED)
pkg_check_modules(SYSTEMD REQUIRED IMPORTED_TARGET libsystemd)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SensorData.msg"
  DEPENDENCIES builtin_interfaces
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Sensor publisher / subscriber
add_executable(sensor_pub src/sensor_pub.cpp)
add_executable(sensor_sub src/sensor_sub.cpp)

ament_target_dependencies(sensor_pub
  rclcpp
  std_msgs
)

ament_target_dependencies(sensor_sub
  rclcpp
  std_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp
)

target_link_libraries(sensor_pub
  "${cpp_typesupport_target}"
)

target_link_libraries(sensor_sub
  "${cpp_typesupport_target}"
)

# GNSS publisher
add_executable(gnss_pub src/gnss_pub.cpp)

ament_target_dependencies(gnss_pub
  rclcpp
  sensor_msgs
)

add_executable(gnss_pub_event src/gnss_pub_event.cpp)

ament_target_dependencies(gnss_pub_event
  rclcpp
  sensor_msgs
)

# IMU publisher
add_executable(imu_pub src/imu_pub.cpp)

ament_target_dependencies(imu_pub
  rclcpp
  sensor_msgs
)

target_link_libraries(imu_pub
  PkgConfig::SYSTEMD
)

# Sensor monitor
add_executable(sensor_monitor src/sensor_monitor.cpp)

ament_target_dependencies(sensor_monitor
  rclcpp
  sensor_msgs
)

# Install executables
install(TARGETS
  sensor_pub
  sensor_sub
  gnss_pub
  gnss_pub_event
  imu_pub
  sensor_monitor
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

