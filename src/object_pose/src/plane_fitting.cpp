#include "plane_fitting.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <random>
#include <utility>

#include <Eigen/Eigenvalues>

namespace object_pose::detail
{
namespace
{

double signed_distance_m(const PlaneModel& plane, const Eigen::Vector3d& point_m)
{
    return plane.normal.dot(point_m) + plane.offset_m;
}

std::vector<std::size_t> sample_indices(
    const std::vector<std::size_t>& remaining_indices,
    std::size_t maximum_points)
{
    if (remaining_indices.size() <= maximum_points)
    {
        return remaining_indices;
    }

    std::vector<std::size_t> sampled_indices;
    sampled_indices.reserve(maximum_points);
    const double stride = static_cast<double>(remaining_indices.size() - 1) /
        static_cast<double>(maximum_points - 1);
    for (std::size_t index = 0; index < maximum_points; ++index)
    {
        const auto position = static_cast<std::size_t>(std::llround(index * stride));
        sampled_indices.push_back(remaining_indices[position]);
    }
    return sampled_indices;
}

std::optional<PlaneModel> plane_from_pair(
    const Eigen::Vector3d& first_point_m,
    const Eigen::Vector3d& second_point_m)
{
    const Eigen::Vector3d difference_m = second_point_m - first_point_m;
    const double length_m = std::hypot(difference_m.x(), difference_m.z());
    if (!std::isfinite(length_m) || length_m <= 1e-6)
    {
        return std::nullopt;
    }

    // 相机水平且方块平放，侧面竖直；其法向只需在 XZ 平面中求解。
    PlaneModel plane;
    plane.normal = Eigen::Vector3d(difference_m.z(), 0.0, -difference_m.x()) / length_m;
    if (plane.normal.dot(first_point_m) > 0.0)
    {
        plane.normal = -plane.normal;
    }
    plane.offset_m = -plane.normal.dot(first_point_m);
    return plane;
}

std::optional<PlaneModel> find_plane_hypothesis(
    const PointCloud& points_m,
    const std::vector<std::size_t>& sampled_indices,
    const PoseEstimatorOptions& options,
    std::mt19937& random_engine)
{
    std::uniform_int_distribution<std::size_t> distribution(0, sampled_indices.size() - 1);
    std::optional<PlaneModel> best_plane;
    std::size_t best_count = 0;
    double best_squared_error_m2 = std::numeric_limits<double>::infinity();

    for (std::size_t iteration = 0; iteration < options.ransac_iterations; ++iteration)
    {
        const auto first_index = sampled_indices[distribution(random_engine)];
        const auto second_index = sampled_indices[distribution(random_engine)];
        const auto plane = plane_from_pair(points_m[first_index], points_m[second_index]);
        if (!plane)
        {
            continue;
        }

        std::size_t inlier_count = 0;
        double squared_error_m2 = 0.0;
        for (const auto point_index : sampled_indices)
        {
            const double distance_m = signed_distance_m(*plane, points_m[point_index]);
            if (std::abs(distance_m) <= options.plane_distance_threshold_m)
            {
                ++inlier_count;
                squared_error_m2 += distance_m * distance_m;
            }
        }

        if (inlier_count > best_count ||
            (inlier_count == best_count && squared_error_m2 < best_squared_error_m2))
        {
            best_count = inlier_count;
            best_squared_error_m2 = squared_error_m2;
            best_plane = plane;
        }
    }
    return best_plane;
}

std::vector<std::size_t> collect_inliers(
    const PointCloud& points_m,
    const std::vector<std::size_t>& remaining_indices,
    const PlaneModel& plane,
    double distance_threshold_m)
{
    std::vector<std::size_t> inlier_indices;
    for (const auto point_index : remaining_indices)
    {
        if (std::abs(signed_distance_m(plane, points_m[point_index])) <= distance_threshold_m)
        {
            inlier_indices.push_back(point_index);
        }
    }
    return inlier_indices;
}

std::optional<PlaneModel> refine_plane(
    const PointCloud& points_m,
    const std::vector<std::size_t>& inlier_indices)
{
    PlaneModel plane;
    for (const auto point_index : inlier_indices)
    {
        plane.centroid_m += points_m[point_index];
    }
    plane.centroid_m /= static_cast<double>(inlier_indices.size());

    // 只拟合 XZ 协方差，保持竖直侧面法向的 Y 分量为零。
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
    for (const auto point_index : inlier_indices)
    {
        const Eigen::Vector3d centered_m = points_m[point_index] - plane.centroid_m;
        const Eigen::Vector2d centered_xz_m(centered_m.x(), centered_m.z());
        covariance.noalias() += centered_xz_m * centered_xz_m.transpose();
    }

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite() ||
        solver.eigenvalues()(1) <= 1e-12)
    {
        return std::nullopt;
    }

    const Eigen::Vector2d normal_xz = solver.eigenvectors().col(0);
    plane.normal = Eigen::Vector3d(normal_xz.x(), 0.0, normal_xz.y());
    if (plane.normal.dot(plane.centroid_m) > 0.0)
    {
        plane.normal = -plane.normal;
    }
    plane.offset_m = -plane.normal.dot(plane.centroid_m);
    return plane;
}

std::optional<PlaneModel> fit_consensus_plane(
    const PointCloud& points_m,
    const std::vector<std::size_t>& remaining_indices,
    const PoseEstimatorOptions& options,
    std::mt19937& random_engine)
{
    const auto sampled_indices = sample_indices(remaining_indices, options.maximum_ransac_points);
    const auto hypothesis = find_plane_hypothesis(
        points_m,
        sampled_indices,
        options,
        random_engine);
    if (!hypothesis)
    {
        return std::nullopt;
    }

    const auto initial_inliers = collect_inliers(
        points_m, remaining_indices, *hypothesis, options.plane_distance_threshold_m);
    if (initial_inliers.size() < options.minimum_plane_points)
    {
        return std::nullopt;
    }
    auto plane = refine_plane(points_m, initial_inliers);
    if (!plane)
    {
        return std::nullopt;
    }

    plane->inlier_indices = collect_inliers(
        points_m, remaining_indices, *plane, options.plane_distance_threshold_m);
    if (plane->inlier_indices.size() < options.minimum_plane_points)
    {
        return std::nullopt;
    }
    for (const auto point_index : plane->inlier_indices)
    {
        const double distance_m = signed_distance_m(*plane, points_m[point_index]);
        plane->mean_squared_distance_m2 += distance_m * distance_m;
    }
    plane->mean_squared_distance_m2 /= static_cast<double>(plane->inlier_indices.size());
    return plane;
}

}

std::vector<PlaneModel> extract_vertical_planes(
    const PointCloud& points_m,
    const PoseEstimatorOptions& options)
{
    std::vector<std::size_t> remaining_indices(points_m.size());
    std::iota(remaining_indices.begin(), remaining_indices.end(), 0);
    std::vector<PlaneModel> planes;

    // 相同输入使用相同采样序列，避免仅因随机种子改变导致结果变化。
    std::mt19937 random_engine;
    while (planes.size() < options.maximum_plane_candidates &&
           remaining_indices.size() >= options.minimum_plane_points)
    {
        auto plane = fit_consensus_plane(points_m, remaining_indices, options, random_engine);
        if (!plane)
        {
            break;
        }

        remaining_indices.erase(
            std::remove_if(
                remaining_indices.begin(),
                remaining_indices.end(),
                [&](std::size_t point_index) {
                    return std::abs(signed_distance_m(*plane, points_m[point_index])) <=
                        options.plane_distance_threshold_m;
                }),
            remaining_indices.end());
        planes.push_back(std::move(*plane));
    }
    return planes;
}

}
