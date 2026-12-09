"""Stock Nav2 bt_navigator (config/bt_no_replan.xml) + waypoint_follower on top of the shims.

    ros2 launch robochief_ros2_control nav2_shim.launch.py
    # beside:  bringup.launch.py use_vicon:=true avoid:=true route:=true nav2:=true
    #          nav2.launch... nav.launch.py (Vicon obstacles), backup.launch.py camera:=true

Then RViz "Nav2 Goal" (/goal_pose) or  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose ...
Needs TF map -> base_link (Vicon map->odom from bringup + odom->base_link).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('robochief_ros2_control')
    cfg = os.path.join(pkg, 'config', 'nav2_shim.yaml')
    bt = os.path.join(pkg, 'config', 'bt_no_replan.xml')
    no = os.path.join(pkg, 'config', 'bt_unsupported.xml')
    return LaunchDescription([
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=[cfg, {'default_nav_to_pose_bt_xml': bt, 'default_nav_through_poses_bt_xml': no}]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower',
             output='screen', parameters=[cfg]),
        # bt_navigator loads the tree on activation and needs the shim action servers up by then
        TimerAction(period=5.0, actions=[
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_nav',
                 output='screen', parameters=[{'autostart': True, 'node_names': ['bt_navigator', 'waypoint_follower'], 'bond_timeout': 4.0}])]),
    ])
