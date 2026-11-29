#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <realsense2_camera_msgs/msg/extrinsics.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace object_camera
{

struct CameraFrame
{
    sensor_msgs::msg::Image::ConstSharedPtr color;
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr color_info;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr depth_info;
    realsense2_camera_msgs::msg::Extrinsics::ConstSharedPtr depth_to_color;
};

class CameraReceiver
{
public:
    using FrameCallback = std::function<void(CameraFrame)>;

    // 由主节点在单线程执行器中使用；回调只提交共享帧，不执行推理。
    CameraReceiver(
        rclcpp::Node& node,
        const std::string& camera_topic_prefix,
        double maximum_stamp_difference_s,
        FrameCallback callback);

private:
    using Image = sensor_msgs::msg::Image;
    using Info = sensor_msgs::msg::CameraInfo;
    using Extrinsics = realsense2_camera_msgs::msg::Extrinsics;
    using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image>;

    void receive_pair(Image::ConstSharedPtr color, Image::ConstSharedPtr depth);

    rclcpp::Node& node_;
    FrameCallback callback_;
    double maximum_stamp_difference_s_;
    std::int64_t previous_color_stamp_ns_{-1};
    Info::ConstSharedPtr color_info_;
    Info::ConstSharedPtr depth_info_;
    Extrinsics::ConstSharedPtr depth_to_color_;
    rclcpp::Subscription<Info>::SharedPtr color_info_subscription_;
    rclcpp::Subscription<Info>::SharedPtr depth_info_subscription_;
    rclcpp::Subscription<Extrinsics>::SharedPtr extrinsics_subscription_;
    message_filters::Subscriber<Image> color_subscription_;
    message_filters::Subscriber<Image> depth_subscription_;
    std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
};

}
