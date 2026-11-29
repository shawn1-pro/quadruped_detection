# object_interfaces

ROS 2 Humble 消息接口包，传递四类物品的识别、跟踪编号和表面采样中心位置。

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
| `objects` | `object_interfaces/Object[]` | 当前帧有有效采样点的目标；无目标时为空 |

`object_interfaces/msg/Object` 包含：

| 字段 | 类型 | 含义 |
|---|---|---|
| `class_id` | `uint8` | 0=food、1=tool、2=instrument、3=medicine |
| `track_id` | `uint32` | 跟踪编号，同类别的不同目标使用不同编号 |
| `confidence` | `float32` | 当前帧检测置信度，范围 [0, 1] |
| `position` | `geometry_msgs/Point` | 表面采样中心经三维滤波后的位置，单位 m |

采样区为 RGB 检测框中央区域，宽、高各占原框的 50%，面积占整框的 1/4（25%）。
通过原始深度到 RGB 的标定映射选出有效深度点，计算其 XYZ 均值，
再经三维卡尔曼滤波得到 `position`；该位置表示可见表面采样中心，不是物品几何中心。

位置使用原深度相机光学坐标系：深度光心为原点，X 向右、Y 向下、Z 向前。
RGB 像素映射不改变输出坐标系，不要求相机调平或固定物品尺寸。

## 发布方约束

发布方负责字段赋值、数值范围和有效性判断，接口包只定义消息结构。
无有效采样点时，本帧数组不包含该目标；二维跟踪编号仍可在窗口显示。
漏检时内部保留轨迹，不对外发布预测位置。

消息结构已调整，电控接收端必须重新生成并编译接口。
