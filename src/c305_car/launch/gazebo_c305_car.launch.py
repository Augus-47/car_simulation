import os
import re

import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_path = get_package_share_directory('c305_car')
    xacro_path = os.path.join(pkg_path, 'urdf', 'c305_car.urdf.xacro')
    rviz_path = os.path.join(pkg_path, 'config', 'display_c305_car.rviz')
    default_world_path = os.path.join(
        pkg_path, 'worlds', 'map4.world')
    gazebo_launch_path = os.path.join(
        get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    world = LaunchConfiguration('world')
    entity = LaunchConfiguration('entity')
    spawn_z = LaunchConfiguration('z')
    steering_bridge_enabled = LaunchConfiguration('steering_bridge')
    sim_adapter_enabled = LaunchConfiguration('sim_adapter')
    sim_adapter_command_bridge = LaunchConfiguration(
        'sim_adapter_command_bridge')
    publish_map_to_odom = LaunchConfiguration('publish_map_to_odom')

    # Raise CycloneDDS's default automatic participant-index ceiling (9).
    # Gazebo, RViz, adapters, controllers and CLI monitors can exceed it.
    cyclonedds_uri = SetEnvironmentVariable(
        'CYCLONEDDS_URI',
        'file://' + os.path.join(
            pkg_path, 'config', 'cyclonedds_localhost.xml'),
    )

    # Expand Xacro in-process and remove XML comments.  gazebo_ros2_control on
    # ROS 2 Humble forwards robot_description through the RCL parameter parser;
    # comments containing YAML-significant text can otherwise make controller
    # manager creation fail even though the URDF itself is valid.
    robot_description_xml = xacro.process_file(xacro_path).toxml()
    robot_description_xml = re.sub(
        r'<!--.*?-->', '', robot_description_xml, flags=re.DOTALL)
    robot_description = ParameterValue(
        robot_description_xml, value_type=str)

    # 发布机器人 TF（Gazebo 中关节状态由 joint_state_broadcaster 提供）
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    # Gazebo provides odom->base_link.  Until a localization/SLAM node owns
    # map->odom, publish an identity transform so the full navigation TF chain
    # is connected.  Disable this when AMCL, SLAM or another localization
    # component publishes map->odom; TF must have exactly one authority.
    map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='sim_map_to_odom',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'map', '--child-frame-id', 'odom',
        ],
        condition=IfCondition(publish_map_to_odom),
        output='screen',
    )

    # 把本包的 share 目录加入 GAZEBO_RESOURCE_PATH，Gazebo 才能找到
    # media/materials/scripts/c305_car.material（自定义半透明材质）。
    # 必须保留系统原有路径，否则 Gazebo 找不到内置材质。
    gazebo_resource_path = SetEnvironmentVariable(
        'GAZEBO_RESOURCE_PATH',
        os.pathsep.join([
            pkg_path,
            os.environ.get('GAZEBO_RESOURCE_PATH', '/usr/share/gazebo-11'),
        ]),
    )

    # 启动 Gazebo（gzserver.launch.py 默认会加载 libgazebo_ros_init.so
    # 与 libgazebo_ros_factory.so，spawn_entity.py 依赖后者）
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch_path),
        launch_arguments={
            'world': world,
            'gui': gui,
            'verbose': 'true',
        }.items(),
    )

    # 把机器人模型生成到 Gazebo 中。z 默认 0.02m，让轮子略高于地面，避免初始穿透。
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', entity,
            '-z', spawn_z,
        ],
        output='screen',
    )

    # 控制器：关节状态广播 + 后轮差速驱动 + 前轮转向位置控制
    # 注意 spawner 必须等模型生成、controller_manager 起来之后再调用，
    # 所以挂在 spawn_entity 的退出事件上（spawn_entity 生成完模型后自动退出）。
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )
    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )
    steering_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'steering_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    load_joint_state_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[joint_state_broadcaster],
        )
    )
    load_diff_drive_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[diff_drive_controller],
        )
    )
    load_steering_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=diff_drive_controller,
            on_exit=[steering_controller],
        )
    )

    # /cmd_vel -> 前轮转向 + 后轮差速。任何键盘遥控（teleop_twist_keyboard）
    # 发布 /cmd_vel 时，两个前轮都会跟着转向。
    steering_bridge = Node(
        package='c305_car',
        executable='cmd_vel_to_ackermann.py',
        name='cmd_vel_to_ackermann',
        parameters=[{
            # 实车标定尺寸；与 urdf/c305_car.urdf.xacro 保持一致
            'wheelbase': 0.82,            # 2 * wheel_x
            'track_width': 0.75,          # 2 * wheel_y
            'max_steering_angle': 0.5,    # 最大中心转角
            'max_wheel_steering_angle': 0.60,
            'use_sim_time': use_sim_time,
            'max_speed': 2.0,
            'max_acceleration': 0.5,
            'max_deceleration': 1.0,
            'max_lateral_acceleration': 1.5,
            'command_timeout': 0.5,
            'ackermann': True,
        }],
        condition=IfCondition(steering_bridge_enabled),
        output='screen',
    )

    # auto_driving 使用 VehicleState 的 /control_cmd 与 /vehicle_info；
    # 仿真适配器负责与本车 /cmd_vel、/odom、/joint_states 双向转换。
    sim_adapter = Node(
        package='c305_sim_adapter',
        executable='sim_adapter',
        name='c305_sim_adapter',
        parameters=[{
            'use_sim_time': use_sim_time,
            'wheelbase': 0.82,
            'track_width': 0.75,
            'max_steering_angle': 0.5,
            'max_forward_speed': 0.70,
            'max_reverse_speed': 0.12,
            'command_timeout': 0.5,
            'publish_vehicle_state': True,
            'enable_command_bridge': ParameterValue(
                sim_adapter_command_bridge, value_type=bool),
        }],
        condition=IfCondition(sim_adapter_enabled),
        # CycloneDDS can transiently fail to create one participant while the
        # Gazebo plugins and ROS nodes all start together. Retry instead of
        # leaving the VehicleState control chain disconnected.
        respawn=True,
        respawn_delay=2.0,
        output='screen',
    )

    # Gazebo derives angular-velocity and acceleration covariance from the
    # sensor noise model. Add an explicit orientation covariance before
    # exposing the standard /imu interface used by localization and EKF nodes.
    imu_conditioner = Node(
        package='c305_sim_adapter',
        executable='imu_conditioner',
        name='imu_conditioner',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/imu/raw',
            'output_topic': '/imu',
            'orientation_stddev': [0.01, 0.01, 0.02],
        }],
        output='screen',
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_path],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用 Gazebo /clock 作为仿真时间'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='是否启动 Gazebo 图形界面（false 为无界面模式）'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='是否同时启动 RViz2'),
        DeclareLaunchArgument(
            'world',
            default_value=default_world_path,
            description='Gazebo world 文件路径'),
        DeclareLaunchArgument(
            'entity', default_value='c305_car',
            description='生成到 Gazebo 中的模型名'),
        DeclareLaunchArgument(
            'z', default_value='0.02',
            description='模型初始高度（m）'),
        DeclareLaunchArgument(
            'steering_bridge', default_value='true',
            description='是否启动 /cmd_vel -> 前轮转向桥接节点'),
        DeclareLaunchArgument(
            'sim_adapter', default_value='true',
            description='是否启动 VehicleState 仿真底盘适配器'),
        DeclareLaunchArgument(
            'sim_adapter_command_bridge', default_value='true',
            description='是否将 /control_cmd 转换并发布到 /cmd_vel'),
        DeclareLaunchArgument(
            'publish_map_to_odom', default_value='true',
            description='发布仿真默认 map->odom；AMCL/SLAM 接管时设为 false'),
        cyclonedds_uri,
        robot_state_publisher,
        map_to_odom,
        gazebo_resource_path,
        gazebo,
        spawn_entity,
        load_joint_state_broadcaster,
        load_diff_drive_controller,
        load_steering_controller,
        steering_bridge,
        sim_adapter,
        imu_conditioner,
        rviz2,
    ])
