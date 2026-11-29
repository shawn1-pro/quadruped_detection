#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace object_pose
{

using PointCloud = std::vector<Eigen::Vector3d>;

struct PoseEstimatorOptions
{
    double plane_distance_threshold_m{0.008};
    double face_extent_tolerance_m{0.02};
    double center_consistency_tolerance_m{0.02};

    // 两侧面法向偏离正交的允许量，默认 10 度；不是 yaw 的精度承诺。
    double adjacent_normal_tolerance_rad{0.17453292519943295};

    std::size_t minimum_plane_points{40};
    std::size_t maximum_ransac_points{1500};
    std::size_t ransac_iterations{200};
    std::size_t maximum_plane_candidates{4};
};

struct CubePoseEstimate
{
    // 深度光学系中的方块几何中心，单位 m；仅在 position_valid 为真时使用。
    Eigen::Vector3d center_m{Eigen::Vector3d::Zero()};

    // 相机水平，绕 -Y 轴，以 +Z 为零、向左为正；范围 [-pi/4, pi/4)。
    // 仅在 yaw_valid 为真时使用。
    double yaw_rad{0.0};
    bool position_valid{false};
    bool yaw_valid{false};
};

class CubePoseEstimator
{
public:
    explicit CubePoseEstimator(const PoseEstimatorOptions& options = {});

    // 点云来自同一帧、同一个检测框，单位 m；X 向右、Y 向下、Z 向前。
    // 方块边长固定为 0.20 m，必须平放，并有足够的完整侧面边界。
    // 无效深度点会被过滤；几何条件不足时返回无效标记，不保留历史位姿。
    CubePoseEstimate estimate(const PointCloud& roi_points_m) const;

private:
    PoseEstimatorOptions options_;
};

}
