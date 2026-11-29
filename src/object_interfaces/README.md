# object_interfaces

ROS 2 Humble 消息接口包，传递四类 20 cm 方块的识别与跟踪结果。

## 依赖与构建

依赖 `ament_cmake`、`rosidl_default_generators`、`rosidl_default_runtime`、
`builtin_interfaces` 和 `geometry_msgs`。

在已加载 ROS 2 Humble 环境的工作空间根目录执行：

```bash
colcon build --packages-select object_interfaces
source install/setup.bash
ros2 interface show object_interfaces/msg/ObjectArray
```

## 消息约定

`object_interfaces/msg/ObjectArray` 包含：

| 字段 | 类型 | 含义 |
|---|---|---|
| `stamp` | `builtin_interfaces/Time` | 本帧 RGB 图像的采集时间，使用 ROS 时间 |
| `objects` | `object_interfaces/Object[]` | 当前帧 xyz 有效的目标；无目标时为空 |

`object_interfaces/msg/Object` 包含：

| 字段 | 类型 | 含义 |
|---|---|---|
| `class_id` | `uint8` | 0=food、1=tool、2=instrument、3=medicine |
| `track_id` | `uint32` | 跟踪编号，同类别的不同目标使用不同编号 |
| `confidence` | `float32` | 当前帧检测置信度，范围 [0, 1] |
| `position` | `geometry_msgs/Point` | 方块几何中心，单位 m |
| `yaw` | `float64` | 方块朝向，单位 rad，仅在 `yaw_valid` 为真时使用 |
| `yaw_valid` | `bool` | 当前朝向是否有效 |

位置固定使用深度相机光学坐标系：深度光心为原点，X 向右、Y 向下、Z 向前。
RGB 与深度的像素对齐不改变输出坐标约定。

调试时相机必须水平放置。yaw 绕相机 -Y 轴，以 +Z 为零方向，向左为正，
按 90 度等价处理，范围为 `[-pi/4, pi/4)`。跨越区间边界时数值会切换，
角度差应按 90 度周期计算。相机倾斜时，该 yaw 不能直接表示地面朝向。

## 发布方约束

发布方负责字段赋值、数值范围和有效性判断，接口包只定义消息结构。
对外只发布当前帧 xyz 有效的滤波结果，不发布可见表面中心作为方块中心。
无法估计朝向时设置 `yaw_valid=false`，接收方忽略 `yaw`。
漏检时内部预测保留轨迹，本帧目标数组不包含该目标。
