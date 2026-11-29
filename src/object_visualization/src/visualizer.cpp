#include "object_visualization/visualizer.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>

#include <opencv2/highgui.hpp>
#include <opencv2/highgui/highgui_c.h>
#include <opencv2/imgproc.hpp>

namespace object_visualization
{
namespace
{

void draw_object(cv::Mat& image, const DisplayObject& object)
{
    static const std::array<std::string, 4> names{
        "food", "tool", "instrument", "medicine"};
    static const std::array<cv::Scalar, 4> colors{
        cv::Scalar(40, 210, 40), cv::Scalar(0, 180, 255),
        cv::Scalar(255, 170, 50), cv::Scalar(80, 80, 240)};
    if (object.class_id >= names.size()) {
        throw std::invalid_argument("绘制目标的类别必须在 0 到 3 之间。");
    }
    const auto& color = colors[object.class_id];
    const std::string id = object.track_id ? std::to_string(*object.track_id) : "--";
    std::vector<std::string> lines{
        names[object.class_id] + " " + cv::format("%.2f", object.confidence) + " id=" + id};
    if (object.position_valid) {
        lines.push_back(cv::format(
            "xyz=(%.3f, %.3f, %.3f) m",
            object.center_m.x, object.center_m.y, object.center_m.z));
        lines.push_back(object.yaw_valid ?
            cv::format("yaw=%.3f rad", object.yaw_rad) : "yaw unavailable");
    } else {
        lines.emplace_back("pose unavailable");
    }
    cv::rectangle(image, object.bbox, color, 2, cv::LINE_AA);
    const int left = std::clamp(static_cast<int>(object.bbox.x), 0, image.cols - 1);
    const int label_height = static_cast<int>(lines.size()) * 18;
    int baseline = static_cast<int>(object.bbox.y) - label_height;
    if (baseline < 24) {
        baseline = static_cast<int>(object.bbox.y) + 18;
    }
    for (const auto& line : lines) {
        const int top = std::clamp(baseline, 12, std::max(12, image.rows - 4));
        cv::putText(image, line, {left, top}, cv::FONT_HERSHEY_SIMPLEX,
            0.43, cv::Scalar::all(0), 3, cv::LINE_AA);
        cv::putText(image, line, {left, top}, cv::FONT_HERSHEY_SIMPLEX,
            0.43, color, 1, cv::LINE_AA);
        baseline += 18;
    }
}

}

cv::Mat Visualizer::render(
    const cv::Mat& bgr_image,
    const std::vector<DisplayObject>& objects,
    const FrameStatistics& statistics)
{
    if (bgr_image.empty() || bgr_image.dims != 2 || bgr_image.type() != CV_8UC3) {
        throw std::invalid_argument("绘图输入必须是非空二维 BGR 图像。");
    }
    cv::Mat image = bgr_image.clone();
    for (const auto& object : objects) {
        draw_object(image, object);
    }
    const std::string text = cv::format(
        "FPS %.1f | pipeline %.1f ms | replaced %llu",
        statistics.processed_fps, statistics.processing_ms,
        static_cast<unsigned long long>(statistics.replaced_frames));
    cv::putText(image, text, {8, 20}, cv::FONT_HERSHEY_SIMPLEX,
        0.5, cv::Scalar::all(0), 3, cv::LINE_AA);
    cv::putText(image, text, {8, 20}, cv::FONT_HERSHEY_SIMPLEX,
        0.5, cv::Scalar::all(255), 1, cv::LINE_AA);
    return image;
}

bool Visualizer::show(const cv::Mat& image)
{
    if (closed_) {
        return false;
    }
    // GTK3 不支持可见性属性，用窗口句柄区分关闭与后端不支持。
    if (window_created_ && cvGetWindowHandle(window_name_.c_str()) == nullptr) {
        window_created_ = false;
        closed_ = true;
        return false;
    }
    if (!image.empty()) {
        if (!window_created_) {
            cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
            window_created_ = true;
        }
        cv::imshow(window_name_, image);
    }
    if (window_created_) {
        const int key = cv::waitKey(1) & 0xff;
        if (key == 27 || key == 'q' || key == 'Q') {
            cv::destroyWindow(window_name_);
            window_created_ = false;
            closed_ = true;
        }
    }
    return !closed_;
}

Visualizer::~Visualizer()
{
    if (!window_created_) {
        return;
    }
    try {
        cv::destroyWindow(window_name_);
    } catch (const cv::Exception&) {
        // 桌面可能已销毁窗口，析构不能再次向外抛出异常。
    }
}

}
