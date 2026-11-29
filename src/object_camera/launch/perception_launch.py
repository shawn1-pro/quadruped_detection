from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def cuda_library_environment(context):
    if LaunchConfiguration("inference_device").perform(context) != "cuda":
        return {}
    prefix = LaunchConfiguration("cuda_env_prefix").perform(context)
    if not prefix:
        return {}

    # 环境可能用目录别名指向同一 Python 版本，按实际路径合并。
    roots = sorted({
        path.resolve()
        for path in Path(prefix).expanduser().glob("lib/python*/site-packages/nvidia")
    })
    if len(roots) != 1:
        raise RuntimeError("cuda_env_prefix 内必须有一个明确的 NVIDIA Python 运行库目录。")
    required_libraries = {
        "cublas": ("libcublas.so.12", "libcublasLt.so.12"),
        "cuda_runtime": ("libcudart.so.12",),
        "curand": ("libcurand.so.10",),
        "cudnn": ("libcudnn.so.9",),
        "cuda_nvrtc": ("libnvrtc.so.12",),
        "nvjitlink": ("libnvJitLink.so.12",),
    }
    directories = []
    for component, libraries in required_libraries.items():
        directory = roots[0] / component / "lib"
        for library in libraries:
            if not (directory / library).is_file():
                raise RuntimeError(f"Conda 环境缺少所需运行库：{directory / library}")
        directories.append(str(directory))

    # 只为识别进程增加 NVIDIA 库，不引入 Conda 的 Python 或通用系统库。
    existing = context.environment.get("LD_LIBRARY_PATH", "")
    if existing:
        directories.append(existing)
    return {"LD_LIBRARY_PATH": ":".join(directories)}


def create_perception_node(context):
    perception = Node(
        package="object_camera",
        executable="object_perception_node",
        name="object_perception",
        output="screen",
        additional_env=cuda_library_environment(context),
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
    return [perception]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("model_path", description="ONNX 模型文件路径。"),
        DeclareLaunchArgument("inference_device", default_value="cuda"),
        DeclareLaunchArgument(
            "cuda_env_prefix",
            default_value=EnvironmentVariable("CONDA_PREFIX", default_value=""),
            description="CUDA 运行库所在 Conda 环境，默认读取已激活环境；空值使用系统路径。",
        ),
        DeclareLaunchArgument("gpu_device_id", default_value="0"),
        DeclareLaunchArgument("confidence_threshold", default_value="0.25"),
        DeclareLaunchArgument("enable_visualization", default_value="true"),
        DeclareLaunchArgument("visualization_max_fps", default_value="30.0"),
        DeclareLaunchArgument("camera_topic_prefix", default_value="/camera/camera"),
        DeclareLaunchArgument("rgb_camera.color_profile", default_value="640x480x30"),
        DeclareLaunchArgument("depth_module.depth_profile", default_value="848x480x30"),
        DeclareLaunchArgument(
            "align_depth.enable",
            default_value="false",
            description="是否额外输出驱动对齐深度；识别内部已完成配准，默认关闭。",
        ),
    ]
    camera_launch_path = (
        Path(get_package_share_directory("object_camera")) / "launch" / "camera_launch.py"
    )
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(camera_launch_path)),
        launch_arguments={
            "rgb_camera.color_profile": LaunchConfiguration("rgb_camera.color_profile"),
            "depth_module.depth_profile": LaunchConfiguration("depth_module.depth_profile"),
            "align_depth.enable": LaunchConfiguration("align_depth.enable"),
        }.items(),
    )
    return LaunchDescription(arguments + [camera, OpaqueFunction(function=create_perception_node)])
