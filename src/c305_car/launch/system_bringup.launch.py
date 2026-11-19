"""Simulation-owned bringup that consumes auto_driving packages read-only."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


VALID_CONTROL_MODES = ('none', 'teleop', 'path_tracking', 'nav2')
VALID_LOCALIZATION_MODES = ('none', 'slam', 'amcl')


def _is_equal(configuration, expected):
    return IfCondition(PythonExpression([
        "'", configuration, "' == '", expected, "'",
    ]))


def _validate(context):
    control = LaunchConfiguration('control_mode').perform(context).strip().lower()
    localization = LaunchConfiguration(
        'localization_mode').perform(context).strip().lower()
    if control not in VALID_CONTROL_MODES:
        raise RuntimeError(
            f"Invalid control_mode '{control}'; expected "
            f"{', '.join(VALID_CONTROL_MODES)}")
    if localization not in VALID_LOCALIZATION_MODES:
        raise RuntimeError(
            f"Invalid localization_mode '{localization}'; expected "
            f"{', '.join(VALID_LOCALIZATION_MODES)}")
    if control == 'nav2' and localization != 'amcl':
        raise RuntimeError('control_mode:=nav2 requires localization_mode:=amcl')
    return []


def generate_launch_description():
    car_share = get_package_share_directory('c305_car')
    nav2_share = get_package_share_directory('nav2_bringup')
    slam_share = get_package_share_directory('slam_toolbox')

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    control_mode = LaunchConfiguration('control_mode')
    localization_mode = LaunchConfiguration('localization_mode')
    use_sensor_sync = LaunchConfiguration('use_sensor_sync')
    use_em_planner = LaunchConfiguration('use_em_planner')
    use_avoidance = LaunchConfiguration('use_avoidance')
    use_yolo = LaunchConfiguration('use_yolo')
    map_file = LaunchConfiguration('map_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    slam_params_file = LaunchConfiguration('slam_params_file')

    # ROS_LOCALHOST_ONLY makes CycloneDDS use automatic participant indices.
    # Its upstream default only probes 0..9, which this bringup can exhaust
    # before a ros2 CLI monitor is opened. Raise the limit for every child.
    cyclonedds_uri = SetEnvironmentVariable(
        'CYCLONEDDS_URI',
        'file://' + os.path.join(
            car_share, 'config', 'cyclonedds_localhost.xml'),
    )

    rewritten_nav2_params = RewrittenYaml(
        source_file=nav2_params_file,
        root_key='',
        param_rewrites={
            'use_sim_time': 'true',
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml':
                PathJoinSubstitution([
                    FindPackageShare('c305_car'), 'config',
                    'navigate_to_pose_ackermann.xml']),
            'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml':
                PathJoinSubstitution([
                    FindPackageShare('c305_car'), 'config',
                    'navigate_through_poses_ackermann.xml']),
        },
        convert_types=True,
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            car_share, 'launch', 'gazebo_c305_car.launch.py')),
        launch_arguments={
            'gui': gui,
            'rviz': rviz,
            'use_sim_time': 'true',
            'steering_bridge': 'true',
            'sim_adapter': 'true',
            # In teleop mode the keyboard owns /cmd_vel. The adapter keeps
            # publishing simulated VehicleState feedback without competing
            # with manual commands.
            'sim_adapter_command_bridge': PythonExpression([
                "'", control_mode, "' != 'teleop'",
            ]),
            'publish_map_to_odom': PythonExpression([
                "'", localization_mode, "' == 'none'",
            ]),
        }.items(),
    )

    sensor_sync = Node(
        package='c305_sim_adapter',
        executable='sensor_sync',
        name='c305_sensor_sync',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'image_topic': LaunchConfiguration('sync_image_topic'),
            'pointcloud_topic': LaunchConfiguration('sync_pointcloud_topic'),
            'queue_size': LaunchConfiguration('sync_queue_size'),
            'max_interval_sec': LaunchConfiguration('sync_max_interval_sec'),
            'qos_reliability': LaunchConfiguration('sync_qos_reliability'),
        }],
        condition=IfCondition(use_sensor_sync),
    )

    em_planner = Node(
        package='emplanner',
        executable='hya_star_node',
        name='hya_star_node',
        output='screen',
        parameters=[
            os.path.join(car_share, 'config', 'emplanner_c305.yaml'),
            {
                'use_sim_time': True,
                # auto_driving currently interprets this value as a wall-timer
                # period in milliseconds. Keep its unstable local-replan path
                # dormant; the goal callback still runs HyaStar global planning.
                'planning_frequency': 3600000,
                'map_yaml_filename': map_file,
                'map_frame_id': 'map',
                'robot_frame_id': 'base_link',
            },
        ],
        remappings=[
            ('/current_lidar_occ_map', '/global_map'),
            ('/planned_path', '/planning/global_path'),
            # RViz's 2D Goal Pose tool publishes /goal_pose while the
            # original EM Planner listens on /end_pose.
            ('/end_pose', '/goal_pose'),
        ],
        condition=IfCondition(PythonExpression([
            "'", control_mode, "' == 'path_tracking' and '",
            use_em_planner, "' == 'true'",
        ])),
    )

    simple_follow = Node(
        package='car_simple_follow',
        executable='simple_follow_node',
        name='simple_follow_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_frame_id': 'base_link',
            'max_vel_x': 0.1,
            'min_vel_x': 0.05,
            'max_vel_theta': 1.0,
            'min_vel_theta': 0.05,
            'k_v': 1.7,
            'k_l': 0.5,
            'k_a': 0.3,
            'lookahead_distance': 1.0,
            'default_speed': 0.08,
            'wheelbase': 0.82,
            'max_steering_angle': 0.5,
        }],
        remappings=[('/planned_trajectory', '/planning/global_path')],
        condition=_is_equal(control_mode, 'path_tracking'),
    )

    laser_avoid = Node(
        package='laser_avoid',
        executable='laser_obstacle_detector',
        name='laser_obstacle_detector_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'safe_distance': 1.0,
            'car_length': 1.44,
            'car_width': 0.88,
            'lidar_position_x': 0.0,
            'lidar_position_y': 0.0,
            'detection_area': [-150.0, 150.0],
            'obstacle_points_threshold': 5,
        }],
        condition=IfCondition(PythonExpression([
            "'", control_mode, "' == 'path_tracking' and '",
            use_avoidance, "' == 'true'",
        ])),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            slam_share, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params_file,
        }.items(),
        condition=_is_equal(localization_mode, 'slam'),
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            nav2_share, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': map_file,
            'params_file': rewritten_nav2_params,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
        condition=_is_equal(localization_mode, 'amcl'),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            nav2_share, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': rewritten_nav2_params,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
        condition=_is_equal(control_mode, 'nav2'),
    )

    yolo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            car_share, 'launch', 'yolo_front.launch.py')),
        launch_arguments={
            'input_image_topic': '/camera_front/image_raw',
            'input_camera_info_topic': '/camera_front/camera_info',
            'device': LaunchConfiguration('yolo_device'),
            'use_sim_time': 'true',
        }.items(),
        condition=IfCondition(use_yolo),
    )

    return LaunchDescription([
        DeclareLaunchArgument('control_mode', default_value='none'),
        DeclareLaunchArgument('localization_mode', default_value='none'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('use_sensor_sync', default_value='true'),
        DeclareLaunchArgument('use_em_planner', default_value='true'),
        DeclareLaunchArgument('use_avoidance', default_value='true'),
        DeclareLaunchArgument('use_yolo', default_value='false'),
        DeclareLaunchArgument('yolo_device', default_value='cpu'),
        DeclareLaunchArgument('sync_image_topic', default_value='/camera_front/image_raw'),
        DeclareLaunchArgument('sync_pointcloud_topic', default_value='/rslidar_points'),
        DeclareLaunchArgument('sync_queue_size', default_value='20'),
        DeclareLaunchArgument('sync_max_interval_sec', default_value='0.2'),
        DeclareLaunchArgument('sync_qos_reliability', default_value='reliable'),
        DeclareLaunchArgument(
            'map_file',
            default_value=os.path.join(
                car_share, 'maps', 'map4', 'map4.yaml')),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=os.path.join(
                car_share, 'config', 'nav2_c305_ackermann.yaml')),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(
                car_share, 'config', 'slam_c305.yaml')),
        OpaqueFunction(function=_validate),
        cyclonedds_uri,
        simulation,
        sensor_sync,
        em_planner,
        simple_follow,
        laser_avoid,
        slam,
        localization,
        navigation,
        yolo,
    ])
