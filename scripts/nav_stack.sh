#!/bin/bash
# Run ON the robot (rc08):   ~/nav_stack.sh start | stop | status
#   MAX_VEL=0.5 MAX_ACC=1.0 REV_SPEED=0.3 BAG=1 ~/nav_stack.sh start
# Same ROS env as the web UI (domain 108, no-SHM DDS profile). start ENERGIZES THE DRIVE (it holds still until a goal comes).
. /run/rc-webui-ros.sh 2>/dev/null
export ROBOT=${ROBOT:-rc08}
LOG=/tmp/nav_real; mkdir -p "$LOG" ~/bags
launch() { local n=$1; shift; setsid nohup ros2 launch robochief_ros2_control "$@" > "$LOG/$n.log" 2>&1 & }

# pkill -f would also match the shell that typed this command line (e.g. an ssh one-liner): skip our own parents
killpat() { local p; for p in $(pgrep -f "$1"); do [ "$p" = "$$" ] || [ "$p" = "$PPID" ] || kill -"$2" "$p" 2>/dev/null; done; }
stop_all() {
  killpat "ros2 bag record" TERM
  killpat "ros2 launch (robochief_ros2_control|realsense2_camera)" TERM
  sleep 5
  # ros2 launch leaves children behind when it is stopped: take them down by name
  PATS='ros2_control_node|robot_state_publisher|joy_node|teleop_node|ekf_node|vicon_map_odom|wp_follower.py|backup.py|rgb_stream.py|vicon_obstacles.py|vicon_subscriber/lib|sub_mqtt|realsense2_camera_node|nav2_bt_navigator|nav2_waypoint_follower|nav2_lifecycle_manager|static_transform_publisher|crazyflie_imu_bridge|heading_hold|safety.py'
  killpat "$PATS" TERM; sleep 3
  killpat "$PATS" KILL; sleep 1
}

case "$1" in
  start)
    launch bringup bringup.launch.py use_crazyflie_imu:=true use_rviz:=false vesc_transport:=serial \
      use_vicon:=true vicon_pose_topic:=/$ROBOT/vicon_pose use_wp_follower:=true avoid:=true route:=true nav2:=true \
      max_vel:=${MAX_VEL:-0.5} max_acc:=${MAX_ACC:-1.0}
    launch vicon nav.launch.py                                   # Vicon subscriber + obstacle cloud (20 Hz)
    launch backup backup.launch.py camera:=true color:=true max_speed:=${REV_SPEED:-0.3}
    sleep 14
    launch nav2 nav2_shim.launch.py                              # bt_navigator + waypoint_follower (waits 5 s for the shims)
    [ -n "$BAG" ] && setsid nohup ros2 bag record -a -x "(.*image.*|.*compressed.*|.*theora.*)" -o ~/bags/nav_$(date +%Y%m%d_%H%M%S) > "$LOG/bag.log" 2>&1 &
    echo "starting; ~25 s until ready. logs: $LOG/*.log   check: $0 status" ;;
  stop) stop_all; echo stopped; $0 status ;;
  status)
    ps -eo pid,etime,args | grep -E "ros2_control_node|wp_follower.py|backup.py|vicon_obstacles.py|sub_mqtt|realsense2_camera_node|nav2_bt_navigator|nav2_waypoint_follower|ros2 bag record" | grep -v grep | cut -c1-110
    echo "---"; ros2 action list 2>/dev/null | tr '\n' ' '; echo ;;
  *) echo "usage: $0 start|stop|status"; exit 1 ;;
esac
