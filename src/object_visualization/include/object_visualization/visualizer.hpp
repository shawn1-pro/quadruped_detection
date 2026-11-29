#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace object_visualization
{

struct DisplayObject
{
    std::uint8_t class_id{0};
    float confidence{0.0F};
    cv::Rect2f bbox;
    std::optional<std::uint32_t> track_id;
    cv::Point3d center_m;
    double yaw_rad{0.0};
    bool position_valid{false};
    bool yaw_valid{false};
};

struct FrameStatistics
{
    double processed_fps{0.0};
    double processing_ms{0.0};
    std::uint64_t replaced_frames{0};
};

class Visualizer
{
public:
    Visualizer() = default;
    ~Visualizer();
    Visualizer(const Visualizer&) = delete;
    Visualizer& operator=(const Visualizer&) = delete;

    // 主处理线程调用，返回独立持有像素的 BGR 图，不修改原图。
    static cv::Mat render(
        const cv::Mat& bgr_image,
        const std::vector<DisplayObject>& objects,
        const FrameStatistics& statistics);

    // 主线程周期调用；空图只处理窗口事件，关闭、Q 或 Esc 返回 false。
    // 此对象的窗口创建、显示和析构必须在同一个主线程中执行。
    bool show(const cv::Mat& image);

private:
    std::string window_name_{"Object perception"};
    bool window_created_{false};
    bool closed_{false};
};

}
