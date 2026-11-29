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
无目标帧也应传入空观测，时间单位为 s；每类每帧最多两个位置有效的观测。
`detection_index` 由调用方填写，用于找回对应检测框。

位置使用恒速卡尔曼滤波，关联按类别和预测中心的三维距离求全局匹配。
匹配距离默认 0.25 m，位置测量标准差默认 0.02 m，加速度标准差默认 1 m/s²。
yaw 以 90 度为周期平滑，时间常数默认 0.08 s。
这些值通过 `TrackerOptions` 调整，不代表实际误差。

短时漏检轨迹在内部预测，默认超过 0.3 s 未观测则删除。
返回值只包含本帧观测到的目标和滤波结果，ID 在当前实例内不复用。
当前帧 yaw 无效时，返回的 `yaw_valid` 仍为假，不对外冒用历史角度。
无效观测或时间、每类超过两个观测时抛出 `std::invalid_argument`。
不使用外观特征或机器人里程计，相机快速运动、交叉遮挡时可能更换 ID。
