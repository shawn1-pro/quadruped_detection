# object_visualization

C++17 OpenCV 绘图库，不创建 ROS 节点、不收发消息。
由主节点直接传入 BGR 图像、`DisplayObject` 列表和 `FrameStatistics`。
窗口显示检测框、类别、置信度、ID、表面中心 xyz、实际处理帧率和被替换的待处理帧数。
中央采样区没有有效深度点时，保留检测框和 ID，显示 `depth unavailable`。

## 依赖与构建

需要 ament_cmake 和 OpenCV 的 core、imgproc、highgui 模块。

```bash
colcon build --packages-select object_visualization --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

使用方查找 `object_visualization`，链接 `object_visualization::object_visualization`。
包含 `object_visualization/visualizer.hpp`。

## 调用约定

`Visualizer::render()` 可在处理线程调用，返回独立持有像素的 BGR 图。
输入检测框为原图像素坐标，`position_valid` 标记当前位置是否有效。
位置为 RGB 检测框中央面积占 1/4、宽高各占 50% 的区域内有效深度点的 XYZ 均值，
经三维卡尔曼滤波后传入，表示可见表面采样中心。
坐标使用原深度光学系，单位 m，X 向右、Y 向下、Z 向前。
未跟踪目标的 `track_id` 留空。
帧率由调用方统计实际完成的处理帧，`processing_ms` 不包括绘图和窗口刷新。

`Visualizer::show()` 必须在主线程周期调用，空图也可以处理已有窗口的事件。
窗口首次收到图像时创建；关闭、Q 或 Esc 后返回 `false`，不再自动重开。
主节点据此停用绘图，识别与消息发布继续运行。
对象必须在创建窗口的线程中析构；图像和绘图参数错误会抛出异常。
无桌面会话时，主节点应通过 `enable_visualization=false` 禁用窗口。
