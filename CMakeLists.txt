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

# --- crazyflie-imu: local (loopback-only) ZMQ link to the Python bridge that
# owns the actual USB/CRTP connection (cflib has no C++ port). Scoped to the
# crazyflie_imu_hardware target so the VESC/kinematics library stays dep-free.
# No protobuf here -- this channel is private and single-consumer, unlike the
# mp1-passthrough uplink which is a schema shared across repos.
include(cmake/CPM.cmake)
CPMAddPackage(
  NAME robochief_zeromq_bridge_cpp_lib
  GIT_REPOSITORY "git@gitlab.cc-asp.fraunhofer.de:robochief/robochief-zeromq-bridge-cpp-lib.git"
  GIT_TAG 7c245a062691836a6a71b9df8a311faa5ba4945f
  OPTIONS "BUILD_EXAMPLES OFF")

add_library(robochief_ros2_control SHARED
  src/vesc_packet.cpp
  src/vesc_transport.cpp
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

# Separate library: it alone pulls in the ZMQ bridge lib, kept off the
# VESC/kinematics library above.
add_library(crazyflie_imu_hardware SHARED
  src/crazyflie_imu_hardware.cpp
)
target_include_directories(crazyflie_imu_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(crazyflie_imu_hardware PRIVATE
  ${robochief_zeromq_bridge_cpp_lib_SOURCE_DIR}/include)
target_link_libraries(crazyflie_imu_hardware robochief_zeromq_bridge_cpp_lib)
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
  controller_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools sensor_msgs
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
endif()

install(TARGETS robochief_ros2_control omni_drive_controller battery_state_broadcaster
  EXPORT export_robochief_ros2_control
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
# Plugin lib loaded at runtime via pluginlib; it links a private CPM target, so
# it is installed but NOT part of the ament export set (nothing links it
# downstream) -- same reasoning as mp1_bridge_hardware on the mp1-passthrough
# branch.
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
  scripts/crazyflie_imu_bridge.py
  scripts/test_imu.py
  scripts/test_pole_pairs.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(robochief_ros2_control omni_drive_controller battery_state_broadcaster)
ament_export_targets(export_robochief_ros2_control)
ament_package()
