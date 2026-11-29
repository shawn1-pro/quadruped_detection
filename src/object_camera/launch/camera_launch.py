from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """启动彩色和深度流，将深度图对齐到彩色图。"""
    stream_arguments = [
        DeclareLaunchArgument(
            "rgb_camera.color_profile",
            default_value="640x480x30",
            description="彩色流配置：宽 x 高 x 帧率。",
        ),
        DeclareLaunchArgument(
            "depth_module.depth_profile",
            default_value="848x480x30",
            description="原始深度流配置：宽 x 高 x 帧率。",
        ),
    ]
    driver_launch_path = (
        Path(get_package_share_directory("realsense2_camera")) / "launch" / "rs_launch.py"
    )

    # 检测框位于彩色图上，因此将深度映射到彩色像素网格；帧配对单独启用。
    camera_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(driver_launch_path)),
        launch_arguments={
            "enable_color": "true",
            "enable_depth": "true",
            "align_depth.enable": "true",
            "enable_sync": "true",
            "rgb_camera.color_profile": LaunchConfiguration("rgb_camera.color_profile"),
            "depth_module.depth_profile": LaunchConfiguration("depth_module.depth_profile"),
        }.items(),
    )
    return LaunchDescription(stream_arguments + [camera_driver])
