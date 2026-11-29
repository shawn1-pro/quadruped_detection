#include "camera_receiver.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace object_camera
{

CameraReceiver::CameraReceiver(
    rclcpp::Node& node,
    const std::string& camera_topic_prefix,
    double maximum_stamp_difference_s,
    FrameCallback callback)
    : node_(node),
      callback_(std::move(callback)),
      maximum_stamp_difference_s_(maximum_stamp_difference_s)
{
    if (camera_topic_prefix.empty() || !callback_ ||
        !std::isfinite(maximum_stamp_difference_s) || maximum_stamp_difference_s <= 0.0) {
        throw std::invalid_argument("相机话题前缀、帧回调或同步时间容差无效。");
    }
    std::string prefix = camera_topic_prefix;
    while (!prefix.empty() && prefix.back() == '/') {
        prefix.pop_back();
    }
    const auto sensor_qos = rclcpp::SensorDataQoS();
    color_info_subscription_ = node_.create_subscription<Info>(
        prefix + "/color/camera_info", sensor_qos,
        [this](Info::ConstSharedPtr info) { color_info_ = std::move(info); });
    depth_info_subscription_ = node_.create_subscription<Info>(
        prefix + "/depth/camera_info", sensor_qos,
        [this](Info::ConstSharedPtr info) { depth_info_ = std::move(info); });
    // 驱动只在标定建立时发布外参，后启动的订阅者需要接收历史值。
    extrinsics_subscription_ = node_.create_subscription<Extrinsics>(
        prefix + "/extrinsics/depth_to_color",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](Extrinsics::ConstSharedPtr extrinsics) {
            depth_to_color_ = std::move(extrinsics);
        });
    const auto image_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    color_subscription_.subscribe(
        &node_, prefix + "/color/image_raw", image_qos.get_rmw_qos_profile());
    depth_subscription_.subscribe(
        &node_, prefix + "/depth/image_rect_raw", image_qos.get_rmw_qos_profile());
    color_subscription_.registerCallback(&CameraReceiver::count_color_frame, this);
    depth_subscription_.registerCallback(&CameraReceiver::count_depth_frame, this);
    synchronizer_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(5), color_subscription_, depth_subscription_);
    synchronizer_->setMaxIntervalDuration(
        rclcpp::Duration::from_seconds(maximum_stamp_difference_s));
    synchronizer_->registerCallback(&CameraReceiver::receive_pair, this);
}

void CameraReceiver::count_color_frame(const Image::ConstSharedPtr&)
{
    color_frames_.fetch_add(1, std::memory_order_relaxed);
}

void CameraReceiver::count_depth_frame(const Image::ConstSharedPtr&)
{
    depth_frames_.fetch_add(1, std::memory_order_relaxed);
}

CameraStatistics CameraReceiver::statistics() const
{
    return {
        color_frames_.load(std::memory_order_relaxed),
        depth_frames_.load(std::memory_order_relaxed),
        synchronized_pairs_.load(std::memory_order_relaxed),
        accepted_pairs_.load(std::memory_order_relaxed)};
}

void CameraReceiver::receive_pair(Image::ConstSharedPtr color, Image::ConstSharedPtr depth)
{
    synchronized_pairs_.fetch_add(1, std::memory_order_relaxed);
    if (!color_info_ || !depth_info_ || !depth_to_color_) {
        RCLCPP_WARN_THROTTLE(
            node_.get_logger(), *node_.get_clock(), 3000,
            "等待彩色/深度 CameraInfo 及 depth_to_color 外参。");
        return;
    }
    const auto valid_info = [](const Image& image, const Info& info) {
        return image.width > 0 && image.height > 0 && image.width == info.width &&
            image.height == info.height && !image.header.frame_id.empty() &&
            image.header.frame_id == info.header.frame_id;
    };
    if (!valid_info(*color, *color_info_) || !valid_info(*depth, *depth_info_)) {
        RCLCPP_WARN_THROTTLE(
            node_.get_logger(), *node_.get_clock(), 3000,
            "图像尺寸或光学坐标系与 CameraInfo 不匹配，本帧丢弃。");
        return;
    }
    const auto color_time = rclcpp::Time(color->header.stamp);
    const auto depth_time = rclcpp::Time(depth->header.stamp);
    if (color_time.nanoseconds() <= previous_color_stamp_ns_ ||
        std::abs((color_time - depth_time).seconds()) > maximum_stamp_difference_s_) {
        RCLCPP_WARN_THROTTLE(
            node_.get_logger(), *node_.get_clock(), 3000,
            "图像时间重复、倒退或超出同步容差，本帧丢弃。");
        return;
    }
    previous_color_stamp_ns_ = color_time.nanoseconds();
    accepted_pairs_.fetch_add(1, std::memory_order_relaxed);
    callback_({std::move(color), std::move(depth), color_info_, depth_info_, depth_to_color_});
}

}
