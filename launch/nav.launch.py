"""Vicon obstacles for wp_follower's avoidance / routing, no robot hardware.

    ros2 launch robochief_ros2_control nav.launch.py [broker:=192.168.4.9]

Starts vicon_subscriber with subscribe_all (every Vicon object -> /<name>/vicon_pose,
this robot's included, named by $ROBOT) and vicon_obstacles.py (every object but
this robot -> /vicon_obstacles). Run beside bringup.launch.py use_vicon:=true
avoid:=true route:=true. Polygons / excludes: config/obstacles.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('robochief_ros2_control')
    robot = os.environ.get('ROBOT') or 'robochief'
    vicon_cfg = os.path.join(pkg, 'config', 'vicon_mqtt.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('broker', default_value='192.168.4.9',
                              description='Vicon MQTT broker (mqtt.lab)'),
        Node(package='vicon_subscriber', executable='sub_mqtt', name='RosPublisher', output='screen',
             parameters=[vicon_cfg, {'path_to_config': vicon_cfg,
                                     'mqtt_ip': LaunchConfiguration('broker'),
                                     'mqtt_client_name': f'ROS2-sub-{robot}-nav-'}]),
        Node(package='robochief_ros2_control', executable='vicon_obstacles.py', name='vicon_obstacles',
             output='screen',
             parameters=[{'robot_name': robot, 'config': os.path.join(pkg, 'config', 'obstacles.yaml'),
                         'rate': 20.0}]),     # 20 Hz is plenty (avoid_stale 0.5 s); 50 Hz cost the N100 follower/bag/wifi
    ])
