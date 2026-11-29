# 保留本帧 RGB 图像的采集时间，使用 ROS 时间。
builtin_interfaces/Time stamp

# 发布方只加入本帧 xyz 有效的目标；漏检预测仅用于内部保持轨迹。
# 位置和朝向遵循 Object 的固定坐标约定，无有效目标时发布空数组。
object_interfaces/Object[] objects
