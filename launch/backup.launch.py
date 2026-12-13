# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Depth-aware reverse behavior (<= 0.5 m/s) on the rear RealSense. Does not start the drive.

    ros2 launch robochief_ros2_control backup.launch.py [camera:=true] [cmd_vel_topic:=/robot/cmd_vel odom_topic:=/robot/odom]
    ros2 topic pub --once /backup/goal std_msgs/Float32 "{data: 0.5}"      # reverse 0.5 m;  0.0 cancels

camera:=true also starts the D455 (depth only, 640x480@15). Leave it false when
another launch already runs it. Mount extrinsic: node params cam_xyz / cam_rpy.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rs = PathJoinSubstitution([FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('color', default_value='false', description='also stream RGB (640x480@5) for viewing'),
        DeclareLaunchArgument('max_speed', default_value='0.5', description='reverse speed [m/s], hard-capped at 0.5 in code'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(rs), condition=IfCondition(LC('camera')),
                                 launch_arguments={'camera_name': 'camera', 'camera_namespace': 'camera',
                                                   'enable_color': LC('color'), 'rgb_camera.color_profile': '640x480x5', 'enable_infra1': 'false',
                                                   'enable_infra2': 'false', 'enable_gyro': 'false',
                                                   'enable_accel': 'false', 'enable_depth': 'true',
                                                   'pointcloud.enable': 'false',
                                                   'depth_module.depth_profile': '640x480x15'}.items()),
        Node(package='robochief_ros2_control', executable='rgb_stream.py', name='rgb_stream', output='screen',
             condition=IfCondition(LC('color'))),
        Node(package='robochief_ros2_control', executable='backup.py', name='backup', output='screen',
             parameters=[{'cmd_vel_topic': LC('cmd_vel_topic'), 'odom_topic': LC('odom_topic'),
                         'max_speed': LC('max_speed'), 'max_dist': 6.0, 'odom_stale': 0.6}]),
    ])
