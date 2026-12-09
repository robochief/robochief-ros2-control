cmake_minimum_required(VERSION 3.16)
project(robochief_ros2_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
# crazyflie_imu_hardware talks CRTP to the Crazyflie over USB itself.
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)

add_library(robochief_ros2_control SHARED
  src/vesc_packet.cpp
  src/vesc_transport.cpp
  src/vesc_serial_packet.cpp
  src/vesc_serial_transport.cpp
  src/vesc_system_hardware.cpp
  src/omni_kinematics.cpp
  src/odometry.cpp
)
target_include_directories(robochief_ros2_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(robochief_ros2_control
  hardware_interface pluginlib rclcpp rclcpp_lifecycle
  geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs realtime_tools
)
pluginlib_export_plugin_description_file(hardware_interface plugins/vesc_system_hardware_plugin.xml)

# Separate library: it alone needs libusb, kept off the VESC/kinematics
# library above.
add_library(crazyflie_imu_hardware SHARED
  src/crazyflie_imu_hardware.cpp
)
target_include_directories(crazyflie_imu_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(crazyflie_imu_hardware SYSTEM PRIVATE ${LIBUSB_INCLUDE_DIRS})
target_link_libraries(crazyflie_imu_hardware ${LIBUSB_LIBRARIES})
ament_target_dependencies(crazyflie_imu_hardware
  hardware_interface pluginlib rclcpp rclcpp_lifecycle
)
pluginlib_export_plugin_description_file(hardware_interface plugins/crazyflie_imu_hardware_plugin.xml)

add_library(omni_drive_controller SHARED
  src/omni_drive_controller.cpp
)
target_include_directories(omni_drive_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(omni_drive_controller robochief_ros2_control)
ament_target_dependencies(omni_drive_controller
  controller_interface pluginlib rclcpp rclcpp_lifecycle
  geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs realtime_tools
)
pluginlib_export_plugin_description_file(controller_interface plugins/omni_drive_controller_plugin.xml)

add_library(battery_state_broadcaster SHARED
  src/battery_state_broadcaster.cpp
)
target_include_directories(battery_state_broadcaster PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(battery_state_broadcaster
  controller_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools sensor_msgs std_msgs
)
pluginlib_export_plugin_description_file(controller_interface plugins/battery_state_broadcaster_plugin.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_vesc_packet test/test_vesc_packet.cpp)
  target_link_libraries(test_vesc_packet robochief_ros2_control)

  ament_add_gtest(test_omni_kinematics test/test_omni_kinematics.cpp)
  target_link_libraries(test_omni_kinematics robochief_ros2_control)

  ament_add_gtest(test_odometry test/test_odometry.cpp)
  target_link_libraries(test_odometry robochief_ros2_control)

  # Header-only PID; only needs the include path.
  ament_add_gtest(test_velocity_controller test/test_velocity_controller.cpp)
  target_include_directories(test_velocity_controller PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)

  # Header-only CRTP framing/parsing; no Crazyflie needed.
  ament_add_gtest(test_crtp test/test_crtp.cpp)
  target_include_directories(test_crtp PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

install(TARGETS robochief_ros2_control omni_drive_controller battery_state_broadcaster
  EXPORT export_robochief_ros2_control
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
# Plugin lib loaded at runtime via pluginlib; nothing links it downstream, so
# it is installed but not part of the ament export set.
install(TARGETS crazyflie_imu_hardware
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES
  plugins/vesc_system_hardware_plugin.xml
  plugins/omni_drive_controller_plugin.xml
  plugins/crazyflie_imu_hardware_plugin.xml
  plugins/battery_state_broadcaster_plugin.xml
  DESTINATION share/${PROJECT_NAME}/plugins
)
install(DIRECTORY config description launch udev DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/safety.py
  scripts/planner_controller.py
  scripts/wp_follower.py
  scripts/path_trajectory.py
  scripts/vfh_avoid.py
  scripts/grid_planner.py
  scripts/vicon_obstacles.py
  scripts/depth_guard.py
  scripts/backup.py
  scripts/nav2_shim.py
  scripts/rgb_stream.py
  scripts/vicon_map_odom.py
  scripts/plan_laser.py
  scripts/crazyflie_imu_bridge.py
  scripts/test_imu.py
  scripts/test_pole_pairs.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(robochief_ros2_control omni_drive_controller battery_state_broadcaster)
ament_export_targets(export_robochief_ros2_control)
ament_package()
