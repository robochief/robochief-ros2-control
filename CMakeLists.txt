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
endif()

install(TARGETS robochief_ros2_control omni_drive_controller
  EXPORT export_robochief_ros2_control
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES
  plugins/vesc_system_hardware_plugin.xml
  plugins/omni_drive_controller_plugin.xml
  DESTINATION share/${PROJECT_NAME}/plugins
)
install(DIRECTORY config description launch udev DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/safety.py
  scripts/planner_controller.py
  scripts/wp_follower.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(robochief_ros2_control omni_drive_controller)
ament_export_targets(export_robochief_ros2_control)
ament_package()
