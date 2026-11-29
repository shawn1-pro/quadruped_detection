from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("model_path", description="ONNX 模型文件路径。"),
        DeclareLaunchArgument("inference_device", default_value="cuda"),
        DeclareLaunchArgument("gpu_device_id", default_value="0"),
        DeclareLaunchArgument("confidence_threshold", default_value="0.25"),
        DeclareLaunchArgument("enable_visualization", default_value="true"),
        DeclareLaunchArgument("visualization_max_fps", default_value="30.0"),
        DeclareLaunchArgument("camera_topic_prefix", default_value="/camera/camera"),
        DeclareLaunchArgument("rgb_camera.color_profile", default_value="640x480x30"),
        DeclareLaunchArgument("depth_module.depth_profile", default_value="848x480x30"),
    ]
    camera_launch_path = (
        Path(get_package_share_directory("object_camera")) / "launch" / "camera_launch.py"
    )
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(camera_launch_path)),
        launch_arguments={
            "rgb_camera.color_profile": LaunchConfiguration("rgb_camera.color_profile"),
            "depth_module.depth_profile": LaunchConfiguration("depth_module.depth_profile"),
        }.items(),
    )
    perception = Node(
        package="object_camera",
        executable="object_perception_node",
        name="object_perception",
        output="screen",
        parameters=[{
            "model_path": ParameterValue(LaunchConfiguration("model_path"), value_type=str),
            "inference_device": ParameterValue(
                LaunchConfiguration("inference_device"), value_type=str
            ),
            "gpu_device_id": ParameterValue(
                LaunchConfiguration("gpu_device_id"), value_type=int
            ),
            "confidence_threshold": ParameterValue(
                LaunchConfiguration("confidence_threshold"), value_type=float
            ),
            "enable_visualization": ParameterValue(
                LaunchConfiguration("enable_visualization"), value_type=bool
            ),
            "visualization_max_fps": ParameterValue(
                LaunchConfiguration("visualization_max_fps"), value_type=float
            ),
            "camera_topic_prefix": ParameterValue(
                LaunchConfiguration("camera_topic_prefix"), value_type=str
            ),
        }],
    )
    return LaunchDescription(arguments + [camera, perception])
