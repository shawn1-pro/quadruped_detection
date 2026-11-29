# object_bringup

物品识别系统的启动包。普通入口默认关闭窗口，debug 入口默认开启窗口。
两者复用 `object_camera` 的完整流程，都会启动 RealSense 相机和识别节点。
算法与电控消息一致，调试入口只增加进程内绘制显示。

## 构建与启动

需要 ROS 2 Humble、`object_camera` 及其依赖，构建配置见 `object_camera/README.md`。
在已加载 ROS 2 环境的工作空间根目录执行：

```bash
colcon build --packages-up-to object_bringup
```

Zsh 使用 `source install/setup.zsh`，Bash 使用 `source install/setup.bash`。
普通启动，不显示窗口：

```bash
ros2 launch object_bringup bringup_launch.py
```

debug 启动，显示检测框、类别、ID、表面中心 xyz 和实际处理帧率：

```bash
ros2 launch object_bringup debug_launch.py
```

两个入口择一运行；相机已被其他驱动进程占用时，应先停止该进程。
关闭窗口、Q 或 Esc 只停用绘图，Ctrl+C 停止整个启动流程。
debug 入口需要桌面显示会话，无显示会话时主节点会停用窗口。
xyz 来自 RGB 检测框中央面积占 1/4、宽高各占 50% 的区域内有效深度点均值，并经三维滤波。
坐标使用原深度光学系，单位 m，X 向右、Y 向下、Z 向前。
无有效采样点时只显示检测框和 ID，不发布该目标位置。
消息结构已调整，电控接收端必须重新生成并编译接口。

## 参数

`model_path` 默认指向 `object_detector` 安装目录中的 `model/best.onnx`。
源模型更新后需重新构建 `object_detector`，才能更新安装副本。
也可通过 `model_path` 显式指定其他模型文件。
模型缺失、格式错误或推理设备初始化失败时，识别节点报错退出，不自动切换设备。

`inference_device`、`gpu_device_id`、`confidence_threshold`、相机流配置、
`camera_topic_prefix` 和 `visualization_max_fps` 沿用现有完整入口的参数。
默认 CUDA 设备为 0，置信度为 0.25；CUDA 运行依赖需预先满足。
显式设置 `enable_visualization` 可以覆盖对应入口的窗口默认值。

如果 CUDA/cuDNN 位于 Conda 环境中，先激活该环境，再加载工作空间环境并启动。
两个入口都会通过 `object_camera` 自动读取 `CONDA_PREFIX`，
把所需 NVIDIA 动态库目录追加到识别进程的 `LD_LIBRARY_PATH`，不必手动 export。
可使用 `cuda_env_prefix` 显式指定环境；空值使用系统运行库，CPU 模式跳过该处理。
此功能复用现有库，不安装软件，也不改变 ROS 的 Python 环境。
支持的目录布局和运行库版本见 `object_camera/README.md`。

查看参数和默认值：

```bash
ros2 launch object_bringup bringup_launch.py --show-args
ros2 launch object_bringup debug_launch.py --show-args
```
