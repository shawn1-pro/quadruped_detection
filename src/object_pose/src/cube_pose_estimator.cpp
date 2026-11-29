#include "object_pose/cube_pose_estimator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

#include "plane_fitting.hpp"

namespace object_pose
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kYawPeriodRad = kPi / 2.0;
constexpr double kCubeSideM = 0.20;
constexpr double kHalfCubeSideM = kCubeSideM / 2.0;

struct FaceObservation
{
    Eigen::Vector3d normal;
    Eigen::Vector3d plane_centroid_m;
    Eigen::Vector3d cube_center_m;
    std::size_t support_points;
    double mean_squared_distance_m2;
};

void validate_options(const PoseEstimatorOptions& options)
{
    const std::array<double, 3> length_tolerances_m{
        options.plane_distance_threshold_m,
        options.face_extent_tolerance_m,
        options.center_consistency_tolerance_m};
    if (!std::all_of(
            length_tolerances_m.begin(),
            length_tolerances_m.end(),
            [](double value) { return std::isfinite(value) && value > 0.0; }))
    {
        throw std::invalid_argument("距离阈值、边长容差和中心一致性容差必须为有限正数。");
    }
    if (options.face_extent_tolerance_m >= kCubeSideM)
    {
        throw std::invalid_argument("face_extent_tolerance_m 必须小于 0.20 m。");
    }
    if (!std::isfinite(options.adjacent_normal_tolerance_rad) ||
        options.adjacent_normal_tolerance_rad <= 0.0 ||
        options.adjacent_normal_tolerance_rad >= kPi / 4.0)
    {
        throw std::invalid_argument("adjacent_normal_tolerance_rad 必须位于 (0, pi/4)。");
    }
    if (options.minimum_plane_points < 3 || options.maximum_ransac_points < 2 ||
        options.ransac_iterations == 0 || options.maximum_plane_candidates == 0)
    {
        throw std::invalid_argument(
            "最少内点数不能小于 3，采样上限不能小于 2，迭代数和候选面上限必须为正。");
    }
}

double normalize_yaw(double angle_rad)
{
    // 先在 90 度周期内求差和平均，最后再归一化，避免边界两侧的角度互相抵消。
    double normalized_rad = std::fmod(angle_rad + kYawPeriodRad / 2.0, kYawPeriodRad);
    if (normalized_rad < 0.0)
    {
        normalized_rad += kYawPeriodRad;
    }
    return normalized_rad - kYawPeriodRad / 2.0;
}

double yaw_from_normal(const Eigen::Vector3d& normal)
{
    return normalize_yaw(std::atan2(-normal.x(), normal.z()));
}

std::optional<FaceObservation> observe_face(
    const PointCloud& points_m,
    const detail::PlaneModel& plane,
    const PoseEstimatorOptions& options)
{
    const Eigen::Vector3d tangent(plane.normal.z(), 0.0, -plane.normal.x());
    double minimum_tangent_m = std::numeric_limits<double>::infinity();
    double maximum_tangent_m = -std::numeric_limits<double>::infinity();
    double minimum_y_m = std::numeric_limits<double>::infinity();
    double maximum_y_m = -std::numeric_limits<double>::infinity();

    for (const auto point_index : plane.inlier_indices)
    {
        const auto& point_m = points_m[point_index];
        const double tangent_position_m = tangent.dot(point_m);
        minimum_tangent_m = std::min(minimum_tangent_m, tangent_position_m);
        maximum_tangent_m = std::max(maximum_tangent_m, tangent_position_m);
        minimum_y_m = std::min(minimum_y_m, point_m.y());
        maximum_y_m = std::max(maximum_y_m, point_m.y());
    }

    const double width_m = maximum_tangent_m - minimum_tangent_m;
    const double height_m = maximum_y_m - minimum_y_m;
    if (std::abs(width_m - kCubeSideM) > options.face_extent_tolerance_m ||
        std::abs(height_m - kCubeSideM) > options.face_extent_tolerance_m)
    {
        return std::nullopt;
    }

    // 采样点均值会随可见点分布偏移，面中心改由完整边界的中点确定。
    const Eigen::Vector3d face_center_m =
        -plane.offset_m * plane.normal +
        0.5 * (minimum_tangent_m + maximum_tangent_m) * tangent +
        Eigen::Vector3d(0.0, 0.5 * (minimum_y_m + maximum_y_m), 0.0);
    const Eigen::Vector3d cube_center_m = face_center_m - kHalfCubeSideM * plane.normal;
    if (!cube_center_m.allFinite() || cube_center_m.z() <= 0.0)
    {
        return std::nullopt;
    }

    return FaceObservation{
        plane.normal,
        plane.centroid_m,
        cube_center_m,
        plane.inlier_indices.size(),
        plane.mean_squared_distance_m2};
}

Eigen::Vector3d matched_cube_normal(double yaw_rad, const Eigen::Vector3d& observed_normal)
{
    const Eigen::Vector3d forward(-std::sin(yaw_rad), 0.0, std::cos(yaw_rad));
    const Eigen::Vector3d lateral(std::cos(yaw_rad), 0.0, std::sin(yaw_rad));
    const double forward_dot = forward.dot(observed_normal);
    const double lateral_dot = lateral.dot(observed_normal);
    Eigen::Vector3d normal = std::abs(forward_dot) >= std::abs(lateral_dot) ?
        forward : lateral;
    if (normal.dot(observed_normal) < 0.0)
    {
        normal = -normal;
    }
    return normal;
}

std::optional<CubePoseEstimate> estimate_pair(
    const FaceObservation& first_face,
    const FaceObservation& second_face,
    const PoseEstimatorOptions& options)
{
    if (std::abs(first_face.normal.dot(second_face.normal)) >
        std::sin(options.adjacent_normal_tolerance_rad))
    {
        return std::nullopt;
    }
    if ((first_face.cube_center_m - second_face.cube_center_m).norm() >
        options.center_consistency_tolerance_m)
    {
        return std::nullopt;
    }

    const double first_yaw_rad = yaw_from_normal(first_face.normal);
    const double yaw_difference_rad = normalize_yaw(
        yaw_from_normal(second_face.normal) - first_yaw_rad);
    const double yaw_rad = normalize_yaw(first_yaw_rad + 0.5 * yaw_difference_rad);
    const Eigen::Vector3d first_normal = matched_cube_normal(yaw_rad, first_face.normal);
    const Eigen::Vector3d second_normal = matched_cube_normal(yaw_rad, second_face.normal);

    // 联合朝向确定后，法向严格正交；以各面点均值重定平面，再向内偏移半个边长。
    const double first_center_offset_m =
        first_normal.dot(first_face.plane_centroid_m) - kHalfCubeSideM;
    const double second_center_offset_m =
        second_normal.dot(second_face.plane_centroid_m) - kHalfCubeSideM;
    Eigen::Vector3d center_m =
        first_center_offset_m * first_normal + second_center_offset_m * second_normal;
    center_m.y() = 0.5 * (first_face.cube_center_m.y() + second_face.cube_center_m.y());
    if (!center_m.allFinite() || center_m.z() <= 0.0 ||
        (center_m - first_face.cube_center_m).norm() > options.center_consistency_tolerance_m ||
        (center_m - second_face.cube_center_m).norm() > options.center_consistency_tolerance_m)
    {
        return std::nullopt;
    }

    return CubePoseEstimate{center_m, yaw_rad, true, true};
}

CubePoseEstimate select_pair(
    const std::vector<FaceObservation>& faces,
    const PoseEstimatorOptions& options)
{
    CubePoseEstimate best_estimate;
    std::size_t best_support_points = 0;
    double best_squared_error_m2 = std::numeric_limits<double>::infinity();

    for (std::size_t first_index = 0; first_index < faces.size(); ++first_index)
    {
        for (std::size_t second_index = first_index + 1;
             second_index < faces.size();
             ++second_index)
        {
            const auto& first_face = faces[first_index];
            const auto& second_face = faces[second_index];
            const auto estimate = estimate_pair(first_face, second_face, options);
            if (!estimate)
            {
                continue;
            }

            const auto support_points = first_face.support_points + second_face.support_points;
            const double squared_error_m2 =
                first_face.mean_squared_distance_m2 + second_face.mean_squared_distance_m2;
            if (support_points > best_support_points ||
                (support_points == best_support_points && squared_error_m2 < best_squared_error_m2))
            {
                best_estimate = *estimate;
                best_support_points = support_points;
                best_squared_error_m2 = squared_error_m2;
            }
        }
    }
    return best_estimate;
}

}

CubePoseEstimator::CubePoseEstimator(const PoseEstimatorOptions& options)
    : options_(options)
{
    validate_options(options_);
}

CubePoseEstimate CubePoseEstimator::estimate(const PointCloud& roi_points_m) const
{
    PointCloud valid_points_m;
    valid_points_m.reserve(roi_points_m.size());
    for (const auto& point_m : roi_points_m)
    {
        if (point_m.allFinite() && point_m.z() > 0.0)
        {
            valid_points_m.push_back(point_m);
        }
    }
    if (valid_points_m.size() < options_.minimum_plane_points)
    {
        return {};
    }

    const auto planes = detail::extract_vertical_planes(valid_points_m, options_);
    std::vector<FaceObservation> faces;
    for (const auto& plane : planes)
    {
        const auto face = observe_face(valid_points_m, plane, options_);
        if (face)
        {
            faces.push_back(*face);
        }
    }
    if (faces.empty())
    {
        return {};
    }
    if (faces.size() == 1)
    {
        const auto& face = faces.front();
        return CubePoseEstimate{face.cube_center_m, yaw_from_normal(face.normal), true, true};
    }

    // 多个完整面无法组成一致的相邻面时，保留无效状态，不退回任意单面结果。
    return select_pair(faces, options_);
}

}
