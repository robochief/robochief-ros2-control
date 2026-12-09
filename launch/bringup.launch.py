import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _ns_topic(robot_name: str, use_namespace_cfg, topic: str):
    """Return a substitution: '/<robot_name><topic>' if use_namespace==true, else '<topic>'."""
    return PythonExpression([
        f'"/{robot_name}{topic}" if "', use_namespace_cfg, f'" == "true" else "{topic}"',
    ])


def generate_launch_description():
    pkg = get_package_share_directory('robochief_ros2_control')

    robot_name = os.environ.get('ROBOCHIEF_NAME', 'robochief')
    # The Vicon object of this robot is named after $ROBOT (rc08 -> /rc08/vicon_pose);
    # rc99 stays the fallback where it is unset.
    vicon_name = os.environ.get('ROBOT') or 'rc99'

    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    use_crazyflie_imu = LaunchConfiguration('use_crazyflie_imu')
    vesc_transport    = LaunchConfiguration('vesc_transport')
    use_rviz          = LaunchConfiguration('use_rviz')
    use_planner       = LaunchConfiguration('use_planner')
    use_wp_follower   = LaunchConfiguration('use_wp_follower')
    use_namespace     = LaunchConfiguration('use_namespace')
    use_vicon         = LaunchConfiguration('use_vicon')
    use_joy             = LaunchConfiguration('use_joy')

    declare_mock = DeclareLaunchArgument(
        'use_mock_hardware',
        default_value='false',
        description='Use mock hardware instead of real VESCs',
    )
    declare_crazyflie_imu = DeclareLaunchArgument(
        'use_crazyflie_imu',
        default_value='false',
        description='Add the CrazyflieImuHardware sensor component (gyro+accel read '
                    'straight off the Crazyflie over USB, in its own thread) for '
                    'closed-loop yaw.',
    )
    declare_vesc_transport = DeclareLaunchArgument(
        'vesc_transport',
        default_value='can',
        description='VESC link: "can" (SocketCAN can0, all three VESCs directly) or '
                    '"serial" (USB /dev/vesc0 to VESC 1, VESCs 2/3 via FORWARD_CAN).',
    )
    declare_rviz = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2',
    )
    declare_planner = DeclareLaunchArgument(
        'use_planner',
        default_value='false',
        description='Launch spline path planner + controller node',
    )
    declare_wp_follower = DeclareLaunchArgument(
        'use_wp_follower',
        default_value='false',
        description='Launch multi-waypoint follower with Qt panel',
    )
    declare_namespace = DeclareLaunchArgument(
        'use_namespace',
        default_value='false',
        description=f'Prefix all robot topics with /{robot_name}/ (set ROBOCHIEF_NAME env var to change)',
    )
    declare_vicon = DeclareLaunchArgument(
        'use_vicon',
        default_value='false',
        description='Use Vicon motion capture as the pose source instead of wheel odometry',
    )
    declare_vicon_pose = DeclareLaunchArgument(
        'vicon_pose_topic',
        default_value=f'/{vicon_name}/vicon_pose',
        description='PoseWithCovarianceStamped from vicon_subscriber (mqtt.launch.py), '
                    'used by wp_follower when use_vicon:=true. Default: /$ROBOT/vicon_pose',
    )
    declare_avoid = DeclareLaunchArgument(
        'avoid', default_value='false',
        description='wp_follower: VFH obstacle avoidance on the /vicon_obstacles cloud (robochief_navigation), needs use_vicon')
    declare_max_vel = DeclareLaunchArgument('max_vel', default_value='8.0', description='wp_follower max_linear_vel [m/s]; use 0.5 for a first drive')
    declare_max_acc = DeclareLaunchArgument('max_acc', default_value='10.0', description='wp_follower max_linear_acc [m/s^2]')
    declare_nav_stack = DeclareLaunchArgument(
        'nav_stack', default_value='false',
        description='a navigation stack (robochief_navigation) sends the plans: wp_follower does not listen to /goal_pose')
    declare_headless = DeclareLaunchArgument(
        'headless', default_value='false', description='wp_follower without its Qt panel (use on the robot)')
    declare_avoid_dispatched = DeclareLaunchArgument(
        'avoid_dispatched', default_value='false',
        description='avoid obstacles while driving dispatched plans too (a navigation stack: true; fleet plans: false)')
    declare_joy = DeclareLaunchArgument(
        'use_joy',
        default_value='true',
        description='Teleop the omni base with a (BT) Xbox joystick via joy + teleop_twist_joy',
    )

    # Topic strings — absolute when use_namespace=false, namespaced when true.
    odom_topic      = _ns_topic(robot_name, use_namespace, '/odom')
    cmd_vel_topic   = _ns_topic(robot_name, use_namespace, '/cmd_vel')
    goal_pose_topic = _ns_topic(robot_name, use_namespace, '/goal_pose')
    vicon_topic     = f'/{robot_name}/odom_vicon'   # always namespaced
    # Vicon publishes in the 'map' frame; wheel odom uses 'odom'.
    plan_frame      = PythonExpression(['"map" if "', use_vicon, '" == "true" else "odom"'])

    # Node namespace for planner/wp_follower only — empty when use_namespace=false.
    node_namespace = PythonExpression(['"', robot_name, '" if "', use_namespace, '" == "true" else ""'])

    robot_description_content = ParameterValue(Command([
        'xacro ',
        os.path.join(pkg, 'description', 'robochief.urdf.xacro'),
        ' use_mock_hardware:=', use_mock_hardware,
        ' use_crazyflie_imu:=', use_crazyflie_imu,
        ' vesc_transport:=', vesc_transport,
    ]), value_type=str)
    robot_description = {'robot_description': robot_description_content}

    controllers_yaml = os.path.join(pkg, 'config', 'controllers.yaml')
    # Without the IMU, closed-loop yaw would block the controller from activating
    # (see config/controllers_no_imu.yaml). With it, controllers.yaml is simply
    # loaded twice.
    controllers_overlay = PythonExpression([
        '"', controllers_yaml, '" if "', use_crazyflie_imu, '" == "true" else "',
        os.path.join(pkg, 'config', 'controllers_no_imu.yaml'), '"'])
    rviz_config      = os.path.join(pkg, 'config', 'planner.rviz')
    arena_yaml       = os.path.join(pkg, 'config', 'arena.yaml')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
        output='screen',
    )

    # Hardware stack stays at root level so controllers.yaml key matching works.
    # When use_namespace=true, remap the controller's /odom and /cmd_vel outputs
    # to the namespaced topics so they connect to the namespaced planner/wp_follower.
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, controllers_yaml, controllers_overlay],
        output='screen',
        remappings=[
            ('/odom',    odom_topic),
            ('/cmd_vel', cmd_vel_topic),
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    omni_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['omni_drive_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    battery_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['battery_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    # Crazyflie as sensor_msgs/Imu, and the wheel+IMU velocity EKF on top of it
    # (/odometry/filtered). Both need the IMU, so both follow use_crazyflie_imu.
    imu_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
        condition=IfCondition(use_crazyflie_imu),
    )

    ekf_velocity_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_velocity',
        output='screen',
        parameters=[os.path.join(pkg, 'config', 'ekf_velocity.yaml')],
        remappings=[('/odom', odom_topic)],
        condition=IfCondition(use_crazyflie_imu),
    )

    arena_boundary_node = Node(
        package='robochief_ros2_control',
        executable='safety.py',
        name='arena_boundary',
        output='screen',
        # Same frame the waypoints are checked in (map with Vicon, else odom).
        parameters=[arena_yaml, {'frame_id': plan_frame}],
    )

    # --- Manual teleop: (BT) Xbox joystick -> /cmd_vel. omni_drive_controller has
    #     use_stamped_vel=false, so teleop_twist_joy's default geometry_msgs/Twist matches.
    #     Hold LB (deadman) to drive; left stick = translate (x fwd / y strafe, holonomic),
    #     right stick X = yaw, RB = turbo. Flip a sign in scale_* if an axis is reversed. ---
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        condition=IfCondition(use_joy),
        parameters=[{
            'device_id': 0,           # /dev/input/js0
            # rc99's pad rests its yaw stick at -0.06..-0.09, which 0.05 let
            # through as a constant -0.03..-0.08 rad/s turn that the yaw loop
            # faithfully tracked (rosbag2_2026_09_29-16_14_18 / -16_40_36).
            'deadzone': 0.12,
            'autorepeat_rate': 20.0,  # keep publishing so teleop does not time out
        }],
    )

    teleop_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy',
        output='screen',
        condition=IfCondition(use_joy),
        remappings=[('/cmd_vel', cmd_vel_topic)],
        parameters=[{
            'require_enable_button': True,
            # Verified against the actual pad (Xbox Wireless Controller on rc99)
            # with `jstest --normal /dev/input/js0` on 2026-09-21 -- button/axis
            # numbering is driver- and pad-specific, so re-verify the same way if
            # this ever silently stops responding on a different controller.
            'enable_button': 7,            # deadman
            'enable_turbo_button': 6,      # turbo
            'axis_linear.x': 3,            # forward/back
            'axis_linear.y': 2,            # strafe L/R
            'axis_angular.yaw': 0,         # yaw
            # Directions were not specified; if any is reversed, negate that scale.
            'scale_linear.x': 4.0,
            # Strafe on in normal mode only. In turbo, any vy loads one rear
            # wheel past its ~176 rad/s limit; the wheel falling short rotates
            # the robot and leaves the yaw loop no headroom, then the stored
            # correction snaps it the other way on release
            # (rosbag2_2026_10_06-16_20_05). Do NOT re-enable by remapping
            # axis_linear.y to an "unused" axis: axes 4/5 are triggers resting
            # at +1.0 (a constant full-speed strafe) and 6/7 are the d-pad.
            # Restore turbo 12.0 once the mixer keeps wheels within limits.
            'scale_linear.y': 4.0,
            'scale_angular.yaw': 2.0,
            'scale_linear_turbo.x': 12.0,
            'scale_linear_turbo.y': 0.0,
            'scale_angular_turbo.yaw': 4.0,
        }],
    )

    # map -> odom from Vicon, so map -> base_link is the Vicon pose: RViz (fixed
    # frame map) draws the robot where Vicon sees it and goals are in Vicon
    # coordinates. Needs vicon_subscriber mqtt.launch.py running.
    vicon_tf_bridge_node = Node(
        package='robochief_ros2_control',
        executable='vicon_map_odom.py',
        name='vicon_map_odom',
        parameters=[{'vicon_pose_topic': LaunchConfiguration('vicon_pose_topic'),
                     'odom_topic': odom_topic}],
        condition=IfCondition(use_vicon),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    planner_node = Node(
        package='robochief_ros2_control',
        executable='planner_controller.py',
        name='planner_controller',
        namespace=node_namespace,
        output='screen',
        condition=IfCondition(use_planner),
        parameters=[arena_yaml, {
            'control_rate': 50.0,
            'lookahead_dist': 0.5,
            'kp_pos': 1.5,
            'kp_heading': 2.0,
            'max_linear_vel': 9.0,
            'max_angular_vel': 4.5,
            'max_linear_acc': 5.0,
            'max_angular_acc': 3.0,
            'max_linear_jerk': 5.0,
            'max_angular_jerk': 15.0,
            'goal_tolerance_pos': 0.03,
            'goal_tolerance_heading': 0.05,
            'spline_tension': 0.5,
            'num_path_points': 300,
            'use_vicon': use_vicon,
            'plan_frame': plan_frame,
            'odom_topic': odom_topic,
            'vicon_topic': vicon_topic,
            'cmd_vel_topic': cmd_vel_topic,
            'goal_pose_topic': goal_pose_topic,
        }],
    )

    wp_follower_node = Node(
        package='robochief_ros2_control',
        executable='wp_follower.py',
        name='wp_follower',
        namespace=node_namespace,
        output='screen',
        condition=IfCondition(use_wp_follower),
        parameters=[arena_yaml, {
            # Timed path trajectory, see wp_follower.py / path_trajectory.py.
            'control_rate':           50.0,
            'kp_pos':                  1.5,
            'kp_heading':              2.0,
            'max_linear_vel':  LaunchConfiguration('max_vel'),
            'max_linear_acc': LaunchConfiguration('max_acc'),
            'max_angular_vel':         3.0,
            'max_angular_acc':         6.0,
            'max_wheel_speed':       150.0,
            'max_tracking_error':      0.5,
            'goal_tolerance_pos':     0.05,
            'goal_tolerance_heading':  0.1,
            'use_vicon':             use_vicon,
            'plan_frame':            plan_frame,
            'odom_topic':           odom_topic,
            'vicon_pose_topic':     LaunchConfiguration('vicon_pose_topic'),
            'cmd_vel_topic':        cmd_vel_topic,
            'goal_pose_topic':      goal_pose_topic,
            'avoid':                LaunchConfiguration('avoid'),
            'avoid_dispatched':     LaunchConfiguration('avoid_dispatched'),
            'nav_stack':            LaunchConfiguration('nav_stack'),
            'headless':             LaunchConfiguration('headless'),
        }],
    )

    return LaunchDescription([
        declare_mock,
        declare_crazyflie_imu,
        declare_vesc_transport,
        declare_rviz,
        declare_planner,
        declare_wp_follower,
        declare_namespace,
        declare_vicon,
        declare_vicon_pose,
        declare_avoid,
        declare_nav_stack,
        declare_headless,
        declare_avoid_dispatched,
        declare_max_vel,
        declare_max_acc,
        declare_joy,
        robot_state_publisher_node,
        control_node,
        joint_state_broadcaster_spawner,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[omni_drive_controller_spawner, battery_state_broadcaster_spawner,
                         imu_broadcaster_spawner],
            )
        ),
        ekf_velocity_node,
        arena_boundary_node,
        joy_node,
        teleop_joy_node,
        vicon_tf_bridge_node,
        rviz_node,
        planner_node,
        wp_follower_node,
    ])
