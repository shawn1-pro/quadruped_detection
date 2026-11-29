# object_detector

C++17 同步检测库，使用 OpenCV 预处理图像，通过 ONNX Runtime 执行推理。
输出二维检测结果，供后续位姿模块使用。

## 依赖与构建

需要 ROS 2 Humble、OpenCV 的 core/imgproc 模块和 ONNX Runtime C++ SDK。
CUDA 推理还需要 GPU 版 SDK 及与其匹配的驱动、CUDA、cuDNN 运行环境。
SDK 头文件和动态库应来自同一版本。

在已加载 ROS 2 Humble 环境的工作空间根目录执行。
`ONNXRUNTIME_ROOT` 应指向已解压的 C++ SDK 根目录：

```bash
colcon build --packages-select object_detector --cmake-args \
  -DONNXRUNTIME_ROOT="$ONNXRUNTIME_ROOT"
source install/setup.bash
```

安装库保留构建时 SDK 动态库目录的运行时搜索路径。
部署时需保留该 SDK 目录；SDK 迁移后应重新指定 `ONNXRUNTIME_ROOT` 构建。
此设置不代替 CUDA、cuDNN 和显卡驱动的运行依赖。

使用库的包应查找 `object_detector`，链接 `object_detector::object_detector`。
接口头文件为 `object_detector/yolo_detector.hpp`。

## 模型约定

模型放在 `model/` 下，初始化时显式传入模型文件路径。

- 一个 FP32 输入，静态维度 `[1, 3, 640, 640]`，RGB/NCHW，数值范围 [0, 1]。
- 一个 FP32 输出，维度 `[1, N, 6]`。
- 每行依次为 `x1, y1, x2, y2, score, class_id`。
- 检测框坐标单位为模型输入图像的像素。
- 输出必须已经是最终检测结果，本库不重复执行 NMS。
- 类别固定为 0=food、1=tool、2=instrument、3=medicine。

预处理采用等比例缩放、居中填充，填充值为 114。
模型不符合约定时初始化失败；运行时也会检查实际输出格式。

## 调用约定

`YoloDetector` 初始化时加载一次模型，逐帧调用 `detect()`：

```cpp
object_detector::DetectorOptions options;
object_detector::YoloDetector detector(model_path, options);
const auto detections = detector.detect(bgr_image);
```

- 输入必须是非空二维 `CV_8UC3` BGR 图像。
- 返回 `Detection` 列表，包含 `class_id`、`confidence` 和 `bbox`。
- `bbox` 为原图坐标下的左上角 x、y、宽、高，使用浮点像素坐标。
- 返回数据独立于推理张量；无目标时返回空列表。
- 接入层保留输入帧的采集时间，以便使用对应的深度图像。

`DetectorOptions` 默认使用 `InferenceDevice::kCuda`、设备 0、置信度阈值 0.25。
需要 CPU 推理时显式选择 `InferenceDevice::kCpu`。
CUDA 不可用或初始化失败时抛出异常，不自动切换到 CPU。
输入格式错误、推理失败或模型输出违反约定时抛出异常，由调用方处理。
