# object_camera

ROS 2 Humble / D435i 接入和主处理节点，使用 RealSense ROS 驱动 4.59.2。
串联 `object_detector`、`object_pose` 和 `object_visualization`。
算法结果在进程内传递，对外只发布 `object_interfaces/ObjectArray`。

## 构建与启动

需要 `realsense2_camera`、`realsense2_camera_msgs`、`rclcpp`、`sensor_msgs`、
`message_filters`、`cv_bridge`、OpenCV 和 ONNX Runtime C++ SDK。
CUDA 推理还需要匹配的 GPU 运行环境，模型契约见 `object_detector`。
加载 ROS 2 Humble 环境，设置 `ONNXRUNTIME_ROOT` 为 C++ SDK 根目录，在工作空间执行：

```bash
colcon build --packages-select object_detector --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DONNXRUNTIME_ROOT="$ONNXRUNTIME_ROOT"
colcon build --packages-up-to object_camera --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch object_camera perception_launch.py \
  model_path:=src/object_detector/model/best.onnx
```

`model_path` 必填；也可使用安装目录中的模型文件或其他完整路径。
启动入口同时启动相机和主节点，默认使用 CUDA 设备 0，并开启绘制窗口。
仅需相机时，原有 `ros2 launch object_camera camera_launch.py` 仍可单独使用。
不连接显示器时设置 `enable_visualization:=false`。
已有相机驱动运行时，可单独启动 `ros2 run object_camera object_perception_node`，
通过 `--ros-args -p model_path:=...` 传入模型，不要再次启动相机驱动。

## 启动参数

| 参数 | 默认值 | 用途 |
|---|---|---|
| `model_path` | 必填 | ONNX 模型路径 |
| `inference_device` | `cuda` | 显式选择 `cuda` 或 `cpu`，不自动回退 |
| `gpu_device_id` | `0` | CUDA 设备编号 |
| `confidence_threshold` | `0.25` | 检测置信度门限 |
| `enable_visualization` | `true` | 是否绘制窗口 |
| `visualization_max_fps` | `30.0` | 绘图频率上限，与实际处理帧率分别统计 |
| `camera_topic_prefix` | `/camera/camera` | 相机图像、标定和外参话题前缀 |
| `rgb_camera.color_profile` | `640x480x30` | 彩色流宽、高、帧率 |
| `depth_module.depth_profile` | `848x480x30` | 原始深度流宽、高、帧率 |

流配置是向驱动请求的值，不保证实际处理达到该帧率。
`ros2 launch object_camera perception_launch.py --show-args` 可查看启动参数。

## 接入和输出

主节点默认订阅前缀 `/camera/camera` 下的 `color/image_raw`、`depth/image_rect_raw`、
对应的 `color/camera_info`、`depth/camera_info` 和 `extrinsics/depth_to_color`。
图像使用传感器 QoS，外参使用 reliable/transient_local 接收驱动保留的标定值。
近似同步容差默认 0.02 s；图像采集时间必须递增，CameraInfo 尺寸和光学系必须匹配。
缺少标定时等待并输出警告；时间倒退后需重启主节点。

深度支持 `16UC1` 毫米和 `32FC1` 米，过滤零值、负值和非有限值。
依据深度 CameraInfo 的 P 反投影原始点，再用深度到彩色外参和 RGB 畸变模型取 ROI。
同一 RGB 像素只保留最近表面的原始深度点，不填补空洞，保留完整检测框边界。
当前支持 D435i 的 RGB `plumb_bob` 五参数模型、深度单位校正旋转和无裁剪 CameraInfo。
驱动仍启用 `align_depth.enable=true` 和 `enable_sync=true`，保留对齐深度图输出。
像素对齐不代表两光心重合，也不保证两路曝光时刻完全一致。

每类只保留置信度最高的两个检测框，位姿估计仍要求完整侧面或相邻双面。
相机应水平放置、方块平放且边长为 0.20 m，不支持仅靠顶面求 yaw。
检测框内背景、遮挡或深度缺失导致几何条件不足时，只显示检测框，不发布该目标。
采集线程只保留一帧待处理数据，处理跟不上时替换旧帧，并统计替换次数。
终端和窗口中的 FPS 来自实际完成帧数；不是相机设置值或定时重复发布值。

默认输出 `/objects`，时间戳来自 RGB 采集时间，位置为深度光学系中的几何中心，单位 m。
yaw 绕相机 -Y，以 +Z 为零、向左为正，范围 `[-pi/4, pi/4)`，单位 rad。
只发布当前帧位置有效的滤波目标，漏检预测仅用于内部保留 ID。
成功处理但没有有效目标时发布空数组；编码、标定或推理异常时跳过本帧并记录错误。
消息字段保持 `object_interfaces` 中的电控接口，不含检测框、帧率或调试状态。

修改驱动的 `camera_name` 或 `camera_namespace` 时，应同步设置 `camera_topic_prefix`。
主节点还提供 `maximum_stamp_difference_s` 参数。
`pose.*` 和 `tracking.*` 与 `object_pose` 的选项同名，启动时通过 ROS 参数设置。
参数仅在启动时读取。窗口关闭、Q 或 Esc 只停用绘图；Ctrl+C 停止整个启动流程。
无桌面显示会话时自动停用绘图；其他窗口错误会记录日志并保留识别流程。
没有机器人姿态和里程计补偿，移动相机下的长期 ID 连续性、2 cm 误差和 30 FPS 需实测。
