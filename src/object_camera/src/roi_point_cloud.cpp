#include "roi_point_cloud.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace object_camera
{
namespace
{

void validate_calibration(const CameraFrame& frame)
{
    const auto& color = *frame.color_info;
    const auto& depth = *frame.depth_info;
    if (color.distortion_model != "plumb_bob" || color.d.size() != 5) {
        throw std::invalid_argument("彩色标定必须为 D435i 的 plumb_bob 五参数模型。");
    }
    const auto valid_values = [](const auto& values) {
        return std::all_of(values.begin(), values.end(), [](double value) {
            return std::isfinite(value);
        });
    };
    if (!valid_values(color.k) || !valid_values(color.d) ||
        !valid_values(depth.p) || !valid_values(depth.r) ||
        !valid_values(frame.depth_to_color->rotation) ||
        !valid_values(frame.depth_to_color->translation) ||
        color.k[0] <= 0.0 || color.k[4] <= 0.0 ||
        depth.p[0] <= 0.0 || depth.p[5] <= 0.0) {
        throw std::invalid_argument("相机内外参存在非有限值或未标定的焦距。");
    }
    for (const auto* info : {&color, &depth}) {
        if (info->binning_x > 1 || info->binning_y > 1 ||
            info->roi.x_offset != 0 || info->roi.y_offset != 0 ||
            (info->roi.width != 0 && info->roi.width != info->width) ||
            (info->roi.height != 0 && info->roi.height != info->height)) {
            throw std::invalid_argument("当前接入不支持裁剪或合并像素后的 CameraInfo。");
        }
    }
    // 当前驱动的原始深度已校正，R 为单位阵，P 不含双目右相机基线。
    for (std::size_t index = 0; index < depth.r.size(); ++index) {
        const double expected = index % 4 == 0 ? 1.0 : 0.0;
        if (std::abs(depth.r[index] - expected) > 1e-6) {
            throw std::invalid_argument("深度校正旋转必须为单位阵。");
        }
    }
    if (std::abs(depth.p[3]) > 1e-6 || std::abs(depth.p[7]) > 1e-6 ||
        std::abs(depth.p[11]) > 1e-6) {
        throw std::invalid_argument("深度投影矩阵不能包含平移。");
    }
}

cv::Matx33f extrinsic_rotation(const CameraFrame& frame)
{
    cv::Matx33f rotation;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            rotation(row, column) =
                static_cast<float>(frame.depth_to_color->rotation[column * 3 + row]);
        }
    }
    if (cv::norm(rotation * rotation.t() - cv::Matx33f::eye()) > 1e-3 ||
        std::abs(cv::determinant(rotation) - 1.0) > 1e-3) {
        throw std::invalid_argument("深度到彩色的外参旋转不是有效旋转矩阵。");
    }
    return rotation;
}

void collect_points(
    const CameraFrame& frame,
    const cv::Mat& depth_image,
    std::vector<cv::Point3f>& depth_points,
    std::vector<cv::Point3f>& color_points)
{
    const auto rotation = extrinsic_rotation(frame);
    const auto& translation = frame.depth_to_color->translation;
    const cv::Vec3f offset(translation[0], translation[1], translation[2]);
    const auto& projection = frame.depth_info->p;
    depth_points.reserve(depth_image.total());
    color_points.reserve(depth_image.total());
    for (int row = 0; row < depth_image.rows; ++row) {
        for (int column = 0; column < depth_image.cols; ++column) {
            const float depth_m = depth_image.type() == CV_16UC1 ?
                depth_image.at<std::uint16_t>(row, column) * 0.001F :
                depth_image.at<float>(row, column);
            if (!std::isfinite(depth_m) || depth_m <= 0.0F) {
                continue;
            }
            const cv::Vec3f point(
                (column - projection[2]) * depth_m / projection[0],
                (row - projection[6]) * depth_m / projection[5], depth_m);
            const cv::Vec3f color_point = rotation * point + offset;
            if (color_point[2] <= 0.0F) {
                continue;
            }
            depth_points.emplace_back(point[0], point[1], point[2]);
            color_points.emplace_back(color_point[0], color_point[1], color_point[2]);
        }
    }
}

std::vector<int> map_visible_points(
    const CameraFrame& frame,
    const std::vector<cv::Point3f>& color_points)
{
    const int width = static_cast<int>(frame.color->width);
    const int height = static_cast<int>(frame.color->height);
    std::vector<int> indices(static_cast<std::size_t>(width) * height, -1);
    if (color_points.empty()) {
        return indices;
    }
    cv::Matx33d intrinsic;
    std::copy(frame.color_info->k.begin(), frame.color_info->k.end(), intrinsic.val);
    std::vector<cv::Point2f> pixels;
    cv::projectPoints(
        color_points, cv::Vec3d::all(0.0), cv::Vec3d::all(0.0),
        intrinsic, frame.color_info->d, pixels);
    std::vector<float> nearest_depth(indices.size(), std::numeric_limits<float>::infinity());
    for (std::size_t index = 0; index < pixels.size(); ++index) {
        const auto& pixel = pixels[index];
        if (!std::isfinite(pixel.x) || !std::isfinite(pixel.y) ||
            pixel.x < -0.5F || pixel.x >= width - 0.5F ||
            pixel.y < -0.5F || pixel.y >= height - 0.5F) {
            continue;
        }
        const int column = static_cast<int>(std::floor(pixel.x + 0.5F));
        const int row = static_cast<int>(std::floor(pixel.y + 0.5F));
        const auto destination = static_cast<std::size_t>(row) * width + column;
        // 同一 RGB 像素只保留最近表面，避免加入被遮住的背景。
        if (color_points[index].z < nearest_depth[destination]) {
            nearest_depth[destination] = color_points[index].z;
            indices[destination] = static_cast<int>(index);
        }
    }
    return indices;
}

}

std::vector<std::optional<cv::Point3d>> RoiPointCloud::estimate_centers(
    const CameraFrame& frame,
    const std::vector<object_detector::Detection>& detections) const
{
    std::vector<std::optional<cv::Point3d>> centers(detections.size());
    if (detections.empty()) {
        return centers;
    }
    validate_calibration(frame);
    if (frame.depth->encoding != sensor_msgs::image_encodings::TYPE_16UC1 &&
        frame.depth->encoding != sensor_msgs::image_encodings::TYPE_32FC1) {
        throw std::invalid_argument("深度图只支持 16UC1 毫米或 32FC1 米。");
    }
    const auto depth = cv_bridge::toCvShare(frame.depth);
    std::vector<cv::Point3f> depth_points;
    std::vector<cv::Point3f> color_points;
    collect_points(frame, depth->image, depth_points, color_points);
    const auto indices = map_visible_points(frame, color_points);
    const int width = static_cast<int>(frame.color->width);
    const int height = static_cast<int>(frame.color->height);
    for (std::size_t index = 0; index < detections.size(); ++index) {
        const auto& box = detections[index].bbox;
        const double center_x = box.x + 0.5 * box.width;
        const double center_y = box.y + 0.5 * box.height;
        const double half_width = 0.05 * box.width;
        const double half_height = 0.05 * box.height;
        // 像素边界向外取整；比例来自原检测框，不随深度空洞改变。
        const int left = std::clamp(
            static_cast<int>(std::floor(center_x - half_width)), 0, width);
        const int top = std::clamp(
            static_cast<int>(std::floor(center_y - half_height)), 0, height);
        const int right = std::clamp(
            static_cast<int>(std::ceil(center_x + half_width)), 0, width);
        const int bottom = std::clamp(
            static_cast<int>(std::ceil(center_y + half_height)), 0, height);
        cv::Point3d sum(0.0, 0.0, 0.0);
        std::size_t valid_points = 0;
        for (int row = top; row < bottom; ++row) {
            for (int column = left; column < right; ++column) {
                const int point_index = indices[static_cast<std::size_t>(row) * width + column];
                if (point_index >= 0) {
                    const auto& point = depth_points[static_cast<std::size_t>(point_index)];
                    sum += cv::Point3d(point.x, point.y, point.z);
                    ++valid_points;
                }
            }
        }
        if (valid_points != 0) {
            centers[index] = sum * (1.0 / static_cast<double>(valid_points));
        }
    }
    return centers;
}

}
