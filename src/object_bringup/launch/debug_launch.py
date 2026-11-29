from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_launch = (
        Path(get_package_share_directory("object_bringup")) / "launch" / "bringup_launch.py"
    )
    visualization = DeclareLaunchArgument(
        "enable_visualization",
        default_value="true",
        description="是否显示绘制窗口，debug 入口默认开启。",
    )
    # 只调整窗口默认值，模型和相机参数继续复用普通入口。
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup_launch)),
        launch_arguments={
            "enable_visualization": LaunchConfiguration("enable_visualization"),
        }.items(),
    )
    return LaunchDescription([visualization, bringup])
