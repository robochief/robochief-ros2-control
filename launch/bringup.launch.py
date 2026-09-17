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

    use_mock_hardware   = LaunchConfiguration('use_mock_hardware')
    use_rviz            = LaunchConfiguration('use_rviz')
    use_planner         = LaunchConfiguration('use_planner')
    use_wp_follower     = LaunchConfiguration('use_wp_follower')
    use_namespace       = LaunchConfiguration('use_namespace')
    use_vicon           = LaunchConfiguration('use_vicon')
    use_joy             = LaunchConfiguration('use_joy')
    use_vfh             = LaunchConfiguration('use_vfh')
    use_heading_hold    = LaunchConfiguration('use_heading_hold')
    use_mp1_passthrough = LaunchConfiguration('use_mp1_passthrough')
    bridge_host         = LaunchConfiguration('bridge_host')

    declare_mock = DeclareLaunchArgument(
        'use_mock_hardware',
        default_value='false',
        description='Use mock hardware instead of real VESCs',
    )
    declare_mp1_passthrough = DeclareLaunchArgument(
        'use_mp1_passthrough',
        default_value='false',
        description='Drive the robot via wheel-velocity setpoints sent to the STM32MP1 '
                    'over ZMQ (mp1-passthrough hardware interface) instead of driving the '
                    'VESCs directly over CAN. Needs the M4 running the wheel-passthrough '
                    'firmware and the RC in PASS mode. Mutually exclusive with '
                    'use_mock_hardware -- if both are set, mock hardware wins.',
    )
    declare_bridge_host = DeclareLaunchArgument(
        'bridge_host',
        default_value='127.0.0.1',
        description='Host where the STM32MP1 bridge ZMQ ports (5555/5556) are reachable. '
                    'Only used when use_mp1_passthrough:=true. Typically the loopback end '
                    'of an SSH port-forward into the robot, or the bridge address directly '
                    'if reachable on the network.',
    )
    declare_rviz = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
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
    declare_joy = DeclareLaunchArgument(
        'use_joy',
        default_value='true',
        description='Teleop the omni base with a (BT) Xbox joystick via joy + teleop_twist_joy',
    )
    declare_vfh = DeclareLaunchArgument(
        'use_vfh',
        default_value='false',
        description='Insert VFH obstacle avoidance between the joystick and the base: '
                    'teleop publishes /joy_vel instead of cmd_vel, vfh_avoid.py deflects '
                    'it around obstacles and publishes cmd_vel. Needs an obstacle cloud on '
                    '/livox/obstacles -- start the livox driver + ground_filter.py yourself, '
                    'or run one of the lio/nav2 bringups which already do. Without a cloud '
                    'the node fails closed (translation blocked, yaw still works) and says so.',
    )

    declare_heading_hold = DeclareLaunchArgument(
        'use_heading_hold',
        default_value='false',
        description='Close a yaw-rate loop around the base so it holds heading while '
                    'driving: teleop publishes /joy_vel, heading_hold.py corrects the '
                    'yaw against the EKF pose and publishes cmd_vel. Translation is '
                    'passed through untouched. Needs a live /odometry/filtered (the '
                    'vicon_ekf_bringup stack); with no fresh pose it passes the stick '
                    'through unchanged, i.e. it degrades to the current open-loop '
                    'behaviour rather than acting on a stale heading.',
    )

    # Topic strings — absolute when use_namespace=false, namespaced when true.
    odom_topic      = _ns_topic(robot_name, use_namespace, '/odom')
    cmd_vel_topic   = _ns_topic(robot_name, use_namespace, '/cmd_vel')
    goal_pose_topic = _ns_topic(robot_name, use_namespace, '/goal_pose')
    # With use_vfh the stick no longer drives the base directly: it becomes
    # operator *intent* on /joy_vel, and vfh_avoid.py owns cmd_vel.
    teleop_out_topic = PythonExpression([
        '"/joy_vel" if "', use_vfh, '" == "true" or "', use_heading_hold,
        '" == "true" else "', cmd_vel_topic, '"',
    ])
    # With both filters on they chain, stick -> vfh -> heading_hold -> base, and
    # only the last one publishes cmd_vel. Letting both publish it would put two
    # publishers on the base's only input, which is a race, not a feature.
    vfh_out_topic = PythonExpression([
        '"/vfh_vel" if "', use_heading_hold, '" == "true" else "', cmd_vel_topic, '"',
    ])
    heading_in_topic = PythonExpression([
        '"/vfh_vel" if "', use_vfh, '" == "true" else "/joy_vel"',
    ])
    vicon_topic     = f'/{robot_name}/odom_vicon'   # always namespaced
    # Vicon publishes in the 'map' frame; wheel odom uses 'odom'.
    plan_frame      = PythonExpression(['"map" if "', use_vicon, '" == "true" else "odom"'])

    # Node namespace for planner/wp_follower only — empty when use_namespace=false.
    node_namespace = PythonExpression(['"', robot_name, '" if "', use_namespace, '" == "true" else ""'])

    robot_description_content = ParameterValue(Command([
        'xacro ',
        os.path.join(pkg, 'description', 'robochief.urdf.xacro'),
        ' use_mock_hardware:=', use_mock_hardware,
        ' use_mp1_passthrough:=', use_mp1_passthrough,
        ' bridge_host:=', bridge_host,
    ]), value_type=str)
    robot_description = {'robot_description': robot_description_content}

    # Separate controllers.yaml for mp1-passthrough: it turns on closed_loop_yaw
    # and the vyaw PID gains, which the VESC-direct setup does not need or want.
    controllers_yaml = PythonExpression([
        '"', os.path.join(pkg, 'config', 'controllers_mp1_passthrough.yaml'),
        '" if "', use_mp1_passthrough, '" == "true" else "',
        os.path.join(pkg, 'config', 'controllers.yaml'), '"',
    ])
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
        parameters=[robot_description, controllers_yaml],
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

    # Publishes /imu/data for bagging. Only meaningful with the mp1-passthrough
    # hardware interface (it's the only one exporting an imu sensor interface),
    # so it's spawned only when that variant is selected.
    imu_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_sensor_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
        condition=IfCondition(use_mp1_passthrough),
    )

    arena_boundary_node = Node(
        package='robochief_ros2_control',
        executable='safety.py',
        name='arena_boundary',
        output='screen',
        parameters=[arena_yaml],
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
            'deadzone': 0.05,
            'autorepeat_rate': 20.0,  # keep publishing so teleop does not time out
        }],
    )

    teleop_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy',
        output='screen',
        condition=IfCondition(use_joy),
        remappings=[('/cmd_vel', teleop_out_topic)],
        parameters=[{
            'require_enable_button': True,
            # Verified against the actual pad (Xbox Wireless Controller on rc00)
            # with `jstest --normal /dev/input/js0` on 2026-09-15 -- button/axis
            # numbering is driver- and pad-specific, so re-verify the same way if
            # this ever silently stops responding on a different controller.
            'enable_button': 5,            # deadman
            'enable_turbo_button': 4,      # turbo
            'axis_linear.x': 4,            # forward/back
            'axis_linear.y': 3,            # strafe L/R
            'axis_angular.yaw': 0,         # yaw
            # Directions were not specified; if any is reversed, negate that scale.
            # Normal linear raised 0.5 -> 4.0 m/s; turbo 5.0 -> 12.0 m/s.
            #
            # STOPPING DISTANCE, at a_max_drive = 5 m/s^2 and before human reaction time:
            #    4 m/s ->  1.6 m and 0.80 s
            #   12 m/s -> 14.4 m and 2.40 s
            #
            # The arena (arena.yaml) is 15 m x 7 m, i.e. +-7.5 m in x and +-3.5 m in y.
            # 12 m/s therefore CANNOT be stopped inside it from the centre in any
            # direction, and is in practice unreachable: accelerating at 5 m/s^2 and
            # braking within the 7.5 m half-length caps the achievable speed at
            # sqrt(a*d) = 6.1 m/s along the long axis, and 4.2 m/s across the short one.
            # The effect of 12.0 is not "the robot reaches 12 m/s" but "the stick no
            # longer limits anything and the robot accelerates until something stops it".
            #
            # Note also that normal (non-turbo) is now 4.0 m/s, so the deadman alone --
            # with no turbo button held -- already commands the arena's practical maximum.
            #
            # Nothing enforces the boundary: scripts/safety.py only publishes it as an
            # RViz marker; it has no cmd_vel subscription and cannot stop the robot. The
            # deadman (button 7) is the only interlock, via cmd_vel_timeout = 0.5 s --
            # which is itself 6 m of travel at 12 m/s.
            #
            # Localization is not the limit: the gyro motion prior was tested to 12 m/s
            # (robochief_localization/config/params.yaml). Measured actual/commanded is
            # about 0.8 (run07/run09 scale fit), so 12.0 commanded is ~9.6 m/s achieved.
            'scale_linear.x': 4.0,
            'scale_linear.y': 4.0,
            'scale_angular.yaw': 1.0,
            'scale_linear_turbo.x': 12.0,
            'scale_linear_turbo.y': 12.0,
            'scale_angular_turbo.yaw': 2.0,
        }],
    )

    # VFH obstacle avoidance: /joy_vel + /livox/obstacles -> cmd_vel.
    # Yaw passes through untouched; only translation is deflected/slowed.
    vfh_avoid_node = Node(
        package='robochief_ros2_control',
        executable='vfh_avoid.py',
        name='vfh_avoid',
        output='screen',
        condition=IfCondition(use_vfh),
        parameters=[{
            'joy_vel_topic': '/joy_vel',
            'cmd_vel_topic': vfh_out_topic,
        }],
    )

    # Yaw-rate loop: the base turns only as fast as the stick asks. See the
    # module docstring in scripts/heading_hold.py for why the feedback is a
    # differentiated yaw and not /odometry/filtered's own twist.angular.z.
    heading_hold_node = Node(
        package='robochief_ros2_control',
        executable='heading_hold.py',
        name='heading_hold',
        output='screen',
        condition=IfCondition(use_heading_hold),
        parameters=[{
            'joy_vel_topic': heading_in_topic,
            'cmd_vel_topic': cmd_vel_topic,
            'odom_topic': '/odometry/filtered',
        }],
    )

    # Bridges rc02/base_footprint (Vicon) → base_link (URDF) so the TF tree
    # is connected and RViz can display the robot model moving with Vicon.
    vicon_tf_bridge_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='vicon_base_link_bridge',
        arguments=['0', '0', '0', '0', '0', '0',
                   f'{robot_name}/base_footprint', 'base_link'],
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
            'control_rate':            50.0,
            # --- Feedforward trajectory tracking (virtual-target follower) ---
            # Speed is feedforward from the traction-aware profile (max_lat_acc /
            # path curvature), NOT kp × position error, so there is no standing
            # lag. Peak is max_linear_vel, auto-ramping down on tight curves.
            'lookahead_dist':           0.4,   # virtual-target lead
            'kp_pos':                   3.5,   # position-feedback gain
            'kd_pos':                   1.0,   # velocity-error damping (anti-ring)
            'kp_heading':               3.0,
            'kd_heading':               0.0,   # yaw-rate damping (raise if yaw hunts)
            'max_linear_vel':           2.0,   # peak speed cap (initial test limit)
            'max_angular_vel':          4.0,
            'max_lat_acc':              3.0,   # cornering -> curve slow-down
            'max_linear_acc':           5.0,   # longitudinal speed ramp
            'max_accel':                9.0,   # traction envelope (vel smoother)
            'max_angular_acc':          4.0,
            'max_linear_jerk':         25.0,
            'max_angular_jerk':        15.0,
            # --- Path & tolerance ---
            'goal_tolerance_pos':       0.08,
            'goal_tolerance_heading':   0.1,
            'spline_tension':           0.5,
            'num_path_points':          500,
            'goal_decel_gain':          1.0,   # raise to brake harder near goal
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
            'control_rate':            50.0,
            # --- Feedforward trajectory tracking (virtual-target follower) ---
            # A reference point runs along the C2 path at the traction-aware
            # speed profile; speed is feedforward (NOT kp × position error), so
            # there is no standing lag. Peak speed is max_linear_vel on the
            # straights and auto-ramps down on tight curves (max_lat_acc / R).
            'lookahead_dist':           0.4,   # virtual-target lead
            'kp_pos':                   3.5,   # position-feedback gain
            'kd_pos':                   1.0,   # velocity-error damping (anti-ring)
            'kp_heading':               3.0,
            'kd_heading':               0.0,   # yaw-rate damping (raise if yaw hunts)
            'max_linear_vel':           2.0,   # peak speed cap (initial test limit)
            'max_angular_vel':          4.0,
            'max_lat_acc':              3.0,   # cornering -> curve slow-down
            'max_linear_acc':           5.0,   # longitudinal speed ramp
            'max_accel':                9.0,   # traction envelope (vel smoother)
            'max_angular_acc':          4.0,
            'max_linear_jerk':         25.0,
            'max_angular_jerk':        15.0,
            'goal_tolerance_pos':       0.08,
            'goal_tolerance_heading':   0.1,
            'spline_tension':           0.5,
            'pts_per_segment':          150,
            'use_vicon':             use_vicon,
            'plan_frame':            plan_frame,
            'odom_topic':           odom_topic,
            'vicon_topic':          vicon_topic,
            'cmd_vel_topic':        cmd_vel_topic,
            'goal_pose_topic':      goal_pose_topic,
        }],
    )

    return LaunchDescription([
        declare_mock,
        declare_mp1_passthrough,
        declare_bridge_host,
        declare_rviz,
        declare_planner,
        declare_wp_follower,
        declare_namespace,
        declare_vicon,
        declare_joy,
        declare_vfh,
        declare_heading_hold,
        robot_state_publisher_node,
        control_node,
        joint_state_broadcaster_spawner,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[omni_drive_controller_spawner, imu_broadcaster_spawner],
            )
        ),
        arena_boundary_node,
        joy_node,
        teleop_joy_node,
        vfh_avoid_node,
        heading_hold_node,
        vicon_tf_bridge_node,
        rviz_node,
        planner_node,
        wp_follower_node,
    ])
