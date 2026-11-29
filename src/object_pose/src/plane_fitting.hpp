#pragma once

#include <cstddef>
#include <vector>

#include "object_pose/cube_pose_estimator.hpp"

namespace object_pose::detail
{

struct PlaneModel
{
    // 法向为单位向量、指向相机，满足 normal.dot(point) + offset_m = 0。
    Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
    double offset_m{0.0};
    Eigen::Vector3d centroid_m{Eigen::Vector3d::Zero()};
    std::vector<std::size_t> inlier_indices;
    double mean_squared_distance_m2{0.0};
};

// 输入点已由估计器过滤；内点索引始终对应原始输入，不对应采样后的数组。
std::vector<PlaneModel> extract_vertical_planes(
    const PointCloud& points_m,
    const PoseEstimatorOptions& options);

}
