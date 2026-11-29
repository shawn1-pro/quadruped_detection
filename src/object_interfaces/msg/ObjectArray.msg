# 保留本帧 RGB 图像的采集时间，使用 ROS 时间。
builtin_interfaces/Time stamp

# 仅包含本帧中央采样区有有效深度点的目标，位置为三维滤波结果。
# 坐标遵循 Object 的约定；无有效目标时发布空数组，不发布漏检预测。
object_interfaces/Object[] objects
