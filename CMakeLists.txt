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

# --- mp1-passthrough: ZMQ + protobuf transport to the STM32MP1 bridge ---
# Fetched via CPM (needs SSH access to gitlab at configure time). Scoped to the
# mp1_bridge_hardware target below so the VESC/kinematics library stays dep-free.
# The proto is pinned to the wheel-velocity branch (907191e) for wheel_*_w_set.
include(cmake/CPM.cmake)
CPMAddPackage(
  NAME robochief_zeromq_bridge_cpp_lib
  GIT_REPOSITORY "git@gitlab.cc-asp.fraunhofer.de:robochief/robochief-zeromq-bridge-cpp-lib.git"
  GIT_TAG 7c245a062691836a6a71b9df8a311faa5ba4945f
  OPTIONS "BUILD_EXAMPLES OFF")
CPMAddPackage(
  NAME robochief-protobuf-definitions
  GIT_REPOSITORY "git@gitlab.cc-asp.fraunhofer.de:robochief/robochief-protobuf-definitions.git"
  GIT_TAG 907191e626894631be6ee8d087384257c556d9d4)
# The proto lib builds STATIC; it links into our SHARED plugin, so it needs PIC.
if(TARGET robochief_protobuf_definitions)
  set_property(TARGET robochief_protobuf_definitions PROPERTY POSITION_INDEPENDENT_CODE ON)
endif()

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

# mp1-passthrough hardware interface (separate lib: it alone pulls in ZMQ/proto).
add_library(mp1_bridge_hardware SHARED
  src/mp1_bridge_hardware.cpp
)
target_include_directories(mp1_bridge_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(mp1_bridge_hardware PRIVATE
  ${robochief_zeromq_bridge_cpp_lib_SOURCE_DIR}/include)
target_link_libraries(mp1_bridge_hardware
  robochief_zeromq_bridge_cpp_lib robochief_protobuf_definitions)
ament_target_dependencies(mp1_bridge_hardware
  hardware_interface pluginlib rclcpp rclcpp_lifecycle
)
pluginlib_export_plugin_description_file(hardware_interface plugins/mp1_bridge_hardware_plugin.xml)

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

install(TARGETS robochief_ros2_control omni_drive_controller
  EXPORT export_robochief_ros2_control
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
# Plugin lib loaded at runtime via pluginlib; it links private CPM targets, so it
# is installed but NOT part of the ament export set (nothing links it downstream).
install(TARGETS mp1_bridge_hardware
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES
  plugins/vesc_system_hardware_plugin.xml
  plugins/omni_drive_controller_plugin.xml
  plugins/mp1_bridge_hardware_plugin.xml
  DESTINATION share/${PROJECT_NAME}/plugins
)
install(DIRECTORY config description launch udev DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/safety.py
  scripts/planner_controller.py
  scripts/wp_follower.py
  scripts/floor_z.py
  scripts/ground_filter.py
  scripts/glim_tf_filter.py
  scripts/vfh_avoid.py
  scripts/check_vicon_ekf.py
  scripts/heading_hold.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(robochief_ros2_control omni_drive_controller)
ament_export_targets(export_robochief_ros2_control)
ament_package()
