import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    car_share = get_package_share_directory('c305_car')
    nav2_share = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    params_file = os.path.join(
        car_share, 'config', 'nav2_c305_ackermann.yaml')
    rewritten_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites={
            'use_sim_time': use_sim_time,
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

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            car_share, 'launch', 'gazebo_c305_car.launch.py')),
        launch_arguments={
            'gui': gui,
            'rviz': 'false',
            'use_sim_time': use_sim_time,
            'steering_bridge': 'true',
            'sim_adapter': 'true',
            'publish_map_to_odom': 'true',
        }.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            nav2_share, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': rewritten_params,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
        }.items(),
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': os.path.join(car_share, 'maps', 'park', 'park.yaml'),
            'frame_id': 'map',
            'use_sim_time': use_sim_time,
        }],
    )
    map_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server'],
            'use_sim_time': use_sim_time,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        gazebo,
        nav2,
        map_server,
        map_lifecycle,
    ])
