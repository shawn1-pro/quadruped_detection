from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    model_path = (
        Path(get_package_share_directory("object_detector")) / "model" / "best.onnx"
    )
    perception_launch = (
        Path(get_package_share_directory("object_camera")) / "launch" / "perception_launch.py"
    )
    arguments = [
        DeclareLaunchArgument(
            "model_path",
            default_value=str(model_path),
            description="ONNX 模型路径，默认使用检测包安装目录中的 best.onnx。",
        ),
        DeclareLaunchArgument(
            "enable_visualization",
            default_value="false",
            description="是否显示绘制窗口，普通入口默认关闭。",
        ),
    ]
    # 完整流程由相机包维护，其他参数沿用被包含入口的声明。
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(perception_launch)),
        launch_arguments={
            "model_path": LaunchConfiguration("model_path"),
            "enable_visualization": LaunchConfiguration("enable_visualization"),
        }.items(),
    )
    return LaunchDescription(arguments + [perception])
