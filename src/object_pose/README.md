# object_pose

C++17 物品跟踪和三维表面位置滤波库。
输入检测框及深度采样位置，输出本帧目标的 ID、位置及有效标记。

## 依赖与构建

需要 ROS 2 Humble 和 Eigen3。
在已加载 ROS 2 Humble 环境的工作空间根目录执行：

```bash
colcon build --packages-select object_pose --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

使用库的包应查找 `object_pose`，链接 `object_pose::object_pose`。
接口头文件为 `object_pose/object_tracker.hpp`。

## 输入输出

主线程按严格递增的图像采集时间调用 `update(timestamp_s, observations)`。
时间单位为 s，无目标帧也应传入空观测；每类每帧最多两个检测框。
每个 `ObjectObservation` 包含类别、置信度、`bbox`、`center_m` 和 `position_valid`。

`BoundingBox` 的 `x_px`、`y_px` 是原 RGB 图中框左上角的像素坐标，
`width_px`、`height_px` 是框宽高，必须为正数。
`detection_index` 由调用方填写，用于找回对应检测框。

`center_m` 由相机接入层提供，为检测框中心区域实测表面点的均值，单位 m。
使用深度光学系：深度光心为原点，X 向右、Y 向下、Z 向前。
位置无效的检测框也应传入，并设置 `position_valid=false`。

返回值包含本帧所有检测框对应的 ID，ID 在当前实例内不复用。
当前位置有效时，返回 `center_m` 为三维滤波结果。
当前位置无效时，返回 `position_valid=false`，不以历史坐标代替当前测量。
调用方只向电控发布当前位置有效的结果，可视化仍可显示无坐标目标的 ID。

## 关联与滤波

身份按同类别检测框与上次观测框的 IoU 做一对一全局关联。
优先匹配更多目标，再选择总 IoU 最大的组合。
匹配检测框就更新轨迹存活时间，不要求当前位置有效。
超过 `missed_timeout_s` 没有匹配检测框则删除轨迹。

三维位置使用恒速卡尔曼滤波，只用当前有效 xyz 测量更新。
首次得到有效坐标，或有效三维测量间隔超过 `missed_timeout_s` 时，
重置三维滤波状态并保留检测框的 ID。

通过 `TrackerOptions` 设置参数：

| 字段 | 默认值 | 用途 |
|---|---|---|
| `association_iou_threshold` | 0.2 | 框关联的最小 IoU，范围 `(0, 1]` |
| `missed_timeout_s` | 0.3 s | 检测框保留时长、三维测量间断重置门限 |
| `measurement_stddev_m` | 0.02 m | 位置测量标准差 |
| `acceleration_stddev_m_s2` | 1.0 m/s² | 恒速模型的加速度标准差 |

参数不代表实际误差；时间和观测无效时抛出 `std::invalid_argument`。
该位置表示可见表面采样区域，不是方块几何中心。
滤波不纠正采样区域混入背景或其他表面造成的偏差。
不预测二维框运动，不使用外观特征或机器人里程计。
相机快速运动造成框重叠不足，或同类目标交叉、遮挡时，仍可能更换或交换 ID。
