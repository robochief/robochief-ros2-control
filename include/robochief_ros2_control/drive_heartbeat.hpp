#pragma once

#include <atomic>

namespace robochief_ros2_control {

/// CLOCK_MONOTONIC seconds of OmniDriveController's last update(), 0 = never.
/// Read by CrazyflieImuHardware to show on the Bolt's status bar that the drive
/// controller is running: a sensor component is told nothing about controllers.
/// Both plugins live in the controller_manager process and link the library
/// that defines this, so they share one instance.
extern std::atomic<double> drive_heartbeat;

}  // namespace robochief_ros2_control
