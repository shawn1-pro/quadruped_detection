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
| `cuda_env_prefix` | 当前 `CONDA_PREFIX` | 提供 NVIDIA 运行库的 Conda 环境；空值使用系统路径 |
| `gpu_device_id` | `0` | CUDA 设备编号 |
| `confidence_threshold` | `0.25` | 检测置信度门限 |
| `enable_visualization` | `true` | 是否绘制窗口 |
| `visualization_max_fps` | `30.0` | 窗口提交频率上限，与实际处理帧率分别统计 |
| `camera_topic_prefix` | `/camera/camera` | 相机图像、标定和外参话题前缀 |
| `rgb_camera.color_profile` | `640x480x30` | 彩色流宽、高、帧率 |
| `depth_module.depth_profile` | `848x480x30` | 原始深度流宽、高、帧率 |
| `align_depth.enable` | `false` | 完整识别时是否额外生成驱动对齐深度图 |

流配置是向驱动请求的值，不保证实际处理达到该帧率。
`ros2 launch object_camera perception_launch.py --show-args` 可查看启动参数。

CUDA 运行库安装在 Conda 的 NVIDIA Python 包目录时，先激活对应环境再启动。
启动文件读取 `CONDA_PREFIX`，也可通过 `cuda_env_prefix` 显式指定环境目录。
当前支持该环境下唯一的 `lib/python*/site-packages/nvidia` 布局，
检查 cuBLAS 12、CUDA Runtime 12、cuRAND 10、cuDNN 9、NVRTC 12 和 nvJitLink 12。
指定环境不符合布局或缺少所需库时，启动配置会报错，不会静默改用其他环境。
CPU 模式跳过此步骤；未指定环境时保留原有系统动态库搜索方式。

仅对识别节点追加 NVIDIA 库目录，并保留原有 `LD_LIBRARY_PATH`。
不改变 ROS 的 Python 路径，不在启动文件内执行 Conda 激活命令。
直接使用 `ros2 run` 时，此启动环境设置不生效，需自行配置库路径。

## 接入和输出

主节点默认订阅前缀 `/camera/camera` 下的 `color/image_raw`、`depth/image_rect_raw`、
对应的 `color/camera_info`、`depth/camera_info` 和 `extrinsics/depth_to_color`。
RGB 和原始深度图像使用 Reliable、KeepLast(5)、Volatile，发布端须提供 Reliable QoS。
CameraInfo 使用传感器 QoS，外参使用 reliable/transient_local 接收驱动保留的标定值。
近似同步容差默认 0.02 s；图像采集时间必须递增，CameraInfo 尺寸和光学系必须匹配。
缺少标定时等待并输出警告；时间倒退后需重启主节点。

深度支持 `16UC1` 毫米和 `32FC1` 米，过滤零值、负值和非有限值。
依据深度 CameraInfo 的 P 反投影原始点，再用深度到彩色外参和 RGB 畸变模型取 ROI。
同一 RGB 像素只保留最近表面的原始深度点，不填补空洞。
当前支持 D435i 的 RGB `plumb_bob` 五参数模型、深度单位校正旋转和无裁剪 CameraInfo。
完整识别默认关闭驱动的 `align_depth.enable`，保留 `enable_sync=true`。
识别内部仍将原始深度点投影到 RGB 检测框，避免驱动和识别重复做整图配准。
单独运行 `camera_launch.py` 时仍默认输出对齐深度图；完整识别中如需该图，
可显式设置 `align_depth.enable:=true`，此时会额外执行驱动对齐。
像素对齐不代表两光心重合，也不保证两路曝光时刻完全一致。

每类只保留置信度最高的两个检测框。取检测框中央区域，宽、高各占原框的 50%，面积占 1/4；
像素边界向外取整并裁剪到图像范围；对区域内有效映射点的原深度系 XYZ 分别取算术均值。
均值作为本帧位置观测，再通过现有三维卡尔曼滤波输出坐标。
该坐标近似检测框中央的局部表面位置，不是方块几何中心，不要求相机调平或物体尺寸固定。
区域可能包含背景、遮挡物或两个面，均值和滤波不能消除这类偏差。
检测框按类别和二维 IoU 关联，ID 续接不依赖当前位置是否有效。
`tracking.association_iou_threshold` 默认 0.2，为框匹配的最小 IoU。
`tracking.missed_timeout_s` 默认 0.3 s，按检测框最近出现时间保留内部轨迹。
中心区域没有有效深度时，仍显示检测框和 ID，位置显示为不可用，不向电控发布该目标。
不以历史坐标补发当前无深度的目标。
采集线程只保留一帧待处理数据，处理跟不上时替换旧帧，并统计替换次数。
开启可视化时，每个处理帧生成结果图，窗口按频率上限读取最新图，不积压旧图。
限频发生在窗口取图端，提前完成的结果会保留到下一次窗口取图。
终端和窗口中的 FPS 来自实际完成帧数；不是相机设置值或定时重复发布值。

终端约每秒输出接收端 RGB/深度、同步配对、通过校验的接入和成功处理帧率。
另行统计窗口提交帧率，只计成功送入 `imshow` 的新图，不代表显示器实际刷新率。
这些接收计数来自本节点回调，不等于相机传感器本身的硬件帧率。
同时输出成功帧的检测、深度采样、跟踪、发布、绘图和队列等待耗时均值。
检测耗时包含 BGR 转换、检测库预处理、推理和解析；处理耗时不含绘图和队列等待。
绘图耗时指处理线程生成叠加图，不包含主线程的窗口事件处理。
首个统计窗口包含启动等待和首帧初始化，不能作为稳定帧率。
RGB/深度接收率低时先检查上游；配对率低时检查时间配对；
输入稳定而处理慢、替换计数增长时，再结合阶段耗时定位处理瓶颈。

默认输出 `/objects`，时间戳来自 RGB 采集时间，位置为原深度光学系中的表面采样滤波坐标，
单位 m，X 向右、Y 向下、Z 向前。消息只含类别、ID、置信度和 position，不含朝向。
只发布当前帧位置有效的滤波目标，漏检预测仅用于内部保留 ID。
成功处理但没有有效目标时发布空数组；编码、标定或推理异常时跳过本帧并记录错误。
消息字段保持 `object_interfaces` 中的电控接口，不含检测框、帧率或调试状态。

修改驱动的 `camera_name` 或 `camera_namespace` 时，应同步设置 `camera_topic_prefix`。
主节点还提供 `maximum_stamp_difference_s` 参数。
`tracking.*` 与 `object_pose` 的选项同名，启动时通过 ROS 参数设置。
参数仅在启动时读取。窗口关闭、Q 或 Esc 只停用绘图；Ctrl+C 停止整个启动流程。
无桌面显示会话时自动停用绘图；其他窗口错误会记录日志并保留识别流程。
没有机器人姿态和里程计补偿，移动相机下的长期 ID 连续性、2 cm 误差和 30 FPS 需实测。
