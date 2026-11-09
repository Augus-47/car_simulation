import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _yolo_python_environment():
    candidates = [
        os.environ.get("YOLO_PYTHONPATH"),
        str(Path.home() / ".local/yolo_ros/lib/python3.10/site-packages"),
        str(Path.home() / "anaconda3/envs/yolo_ros/lib/python3.10/site-packages"),
    ]
    site_packages = next(
        (path for path in candidates if path and Path(path).is_dir()), None
    )
    pythonpath = os.environ.get("PYTHONPATH", "")
    if site_packages:
        pythonpath = site_packages + (os.pathsep + pythonpath if pythonpath else "")
    return {"PYTHONPATH": pythonpath} if pythonpath else {}


def generate_launch_description():
    package_share = get_package_share_directory("c305_car")
    model_default = os.path.join(package_share, "weights", "yolov8n.pt")

    input_image_topic = LaunchConfiguration("input_image_topic")
    input_camera_info_topic = LaunchConfiguration("input_camera_info_topic")
    namespace = LaunchConfiguration("namespace")
    detector_name = LaunchConfiguration("detector_name")
    model = LaunchConfiguration("model")
    device = LaunchConfiguration("device")
    use_sim_time = LaunchConfiguration("use_sim_time")
    image_reliability = LaunchConfiguration("image_reliability")

    detector = Node(
        package="yolo_ros",
        executable="yolo_node",
        name=detector_name,
        namespace=namespace,
        output="screen",
        additional_env=_yolo_python_environment(),
        parameters=[
            {
                "model": model,
                "device": device,
                "camera_info_topic": input_camera_info_topic,
                "image_reliability": image_reliability,
                "use_sim_time": use_sim_time,
            }
        ],
        remappings=[("image_raw", input_image_topic)],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "input_image_topic", default_value="/camera_front/image_raw"
            ),
            DeclareLaunchArgument(
                "input_camera_info_topic", default_value="/camera_front/camera_info"
            ),
            DeclareLaunchArgument("namespace", default_value="yolo_front"),
            DeclareLaunchArgument(
                "detector_name", default_value="yolo_front_detector"
            ),
            DeclareLaunchArgument("model", default_value=model_default),
            DeclareLaunchArgument("device", default_value="cpu"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("image_reliability", default_value="1"),
            detector,
        ]
    )
