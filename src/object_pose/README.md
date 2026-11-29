# object_pose

C++17 方块位姿估计和跟踪库，输入单帧 ROI 点云，输出几何中心和 yaw。
方块边长固定为 0.20 m，支持完整侧面和相邻双面。

## 依赖与构建

需要 ROS 2 Humble 和 Eigen3。
在已加载 ROS 2 Humble 环境的工作空间根目录执行：

```bash
colcon build --packages-select object_pose --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

使用库的包应查找 `object_pose`，链接 `object_pose::object_pose`。
接口头文件为 `object_pose/cube_pose_estimator.hpp`。

## 输入输出

输入 `PointCloud` 是 `std::vector<Eigen::Vector3d>`，要求：

- 全部点来自同一帧、同一个候选方块的 ROI，单位 m。
- 使用深度光学系，深度光心为原点，X 向右、Y 向下、Z 向前。
- 方块平放，相机保持水平；可见侧面应有足够的上下和左右边界。
- 保留面边界点；可以包含少量背景，不应混入多个方块。

非有限点和 Z 非正的点会被过滤。
检测框与深度图的标定映射由接入层完成，采集时间、类别和检测置信度由调用方保留。

```cpp
object_pose::CubePoseEstimator estimator;
const auto pose = estimator.estimate(roi_points_m);
```

`CubePoseEstimate` 包含：

| 字段 | 含义 |
|---|---|
| `center_m` | 方块几何中心，单位 m，仅在 `position_valid` 为真时使用 |
| `yaw_rad` | 单位 rad，仅在 `yaw_valid` 为真时使用 |
| `position_valid` | 当前位置是否通过几何筛选 |
| `yaw_valid` | 当前朝向是否通过几何筛选 |

yaw 绕相机 -Y 轴，以 +Z 为零、向左为正。
相差 90 度视为等价，范围为 `[-pi/4, pi/4)`。
跨越区间边界时数值会切换，角度差应按 90 度周期计算。

## 几何处理

侧面竖直，因此在 XZ 平面拟合直线即可确定侧面法向。
RANSAC 使用两点生成候选模型，再用全量内点的最小二乘结果精修。
假设评分限制采样点数，精修和边界恢复仍使用未降采样的内点。
每帧使用相同的随机引擎初始状态，不保留历史位姿。

单面根据边界中点恢复面中心，再沿外法向向内偏移 0.10 m。
双面先检查正交关系和各自中心的一致性，再联合朝向和半边长约束求中心；
高度由两面上下边界的中点共同确定。
多个相邻面组合均有效时，优先选择总内点数较多、残差较小的组合。

点不足、跨度不符或多个完整面无法组成一致相邻面时，返回无效标记。
仅有顶面、严重遮挡、相机倾斜不在当前支持范围内。
无效时接收方应忽略数值；非法选项会抛出 `std::invalid_argument`。

## 选项

通过 `PoseEstimatorOptions` 设置，不依赖 ROS 参数或配置文件。

| 字段 | 默认值 | 用途 |
|---|---|---|
| `plane_distance_threshold_m` | 0.008 m | 平面内点距离阈值 |
| `face_extent_tolerance_m` | 0.02 m | 面宽、高相对 0.20 m 的允许偏差 |
| `center_consistency_tolerance_m` | 0.02 m | 双面中心的一致性容差 |
| `adjacent_normal_tolerance_rad` | 约 0.1745 rad | 两侧面法向偏离正交的允许量 |
| `minimum_plane_points` | 40 | 最少平面内点数 |
| `maximum_ransac_points` | 1500 | 假设评分的采样点数上限 |
| `ransac_iterations` | 200 | 每个候选面的采样次数上限 |
| `maximum_plane_candidates` | 4 | 提取候选面的数量上限 |

长度阈值必须为有限正数，面尺寸容差小于 0.20 m，角度容差位于 `(0, pi/4)`。
最少内点数至少为 3，采样上限至少为 2，迭代数和候选面数量必须为正。
这些默认值是几何筛选条件；有效标记不代表已证明位置误差小于 2 cm。

## 跟踪

`object_pose/object_tracker.hpp` 提供 `ObjectTracker`，与位姿估计器相互独立。
主线程按严格递增的图像采集时间调用 `update(timestamp_s, observations)`。
无目标帧也应传入空观测，时间单位为 s；每类每帧最多两个检测框。
每个 `ObjectObservation` 包含类别、置信度、`bbox`、位姿及有效标记。
`BoundingBox` 的 `x_px`、`y_px` 是左上角像素坐标，`width_px`、`height_px` 是框宽高。
位姿无效的检测框也应传入，并设置 `position_valid=false`。
`detection_index` 由调用方填写，用于找回对应检测框。

身份按同类别检测框与上次观测框的 IoU 做一对一全局关联。
优先匹配更多目标，再选择总 IoU 最大的组合。
`association_iou_threshold` 默认 0.2，替代原来的 `association_distance_m`。
匹配检测框就更新轨迹存活时间，不要求当前位姿有效。
`missed_timeout_s` 默认 0.3 s，超过该时间没有匹配检测框则删除轨迹。

三维位置使用恒速卡尔曼滤波，只用当前有效 xyz 测量更新。
首次得到有效坐标，或有效三维测量间隔超过 `missed_timeout_s` 时，
重置三维滤波状态并保留检测框的 ID。
位置测量标准差默认 0.02 m，加速度标准差默认 1 m/s²。
yaw 以 90 度为周期平滑，时间常数默认 0.08 s。
这些值通过 `TrackerOptions` 调整，不代表实际误差。

返回值包含本帧所有检测框对应的 ID，ID 在当前实例内不复用。
当前位姿无效时返回 `position_valid=false`，不以历史坐标代替当前测量。
只有当前位置和 yaw 均有效时，返回的 `yaw_valid` 才为真。
调用方只向电控发布当前位置有效的结果；可视化仍可显示无坐标目标的 ID。
无效观测或时间、每类超过两个观测时抛出 `std::invalid_argument`。
不预测二维框运动，不使用外观特征或机器人里程计。
相机快速运动造成框重叠不足，或同类目标交叉、遮挡时，仍可能更换或交换 ID。
