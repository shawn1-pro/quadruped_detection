#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <object_interfaces/msg/object_array.hpp>
#include <object_pose/object_tracker.hpp>
#include <object_visualization/visualizer.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include "camera_receiver.hpp"
#include "roi_point_cloud.hpp"

namespace object_camera
{
namespace
{

using Clock = std::chrono::steady_clock;
using Detection = object_detector::Detection;
using TrackedObject = object_pose::TrackedObject;

std::vector<Detection> select_candidates(std::vector<Detection> detections)
{
    std::stable_sort(detections.begin(), detections.end(), [](const auto& left, const auto& right) {
        return left.confidence > right.confidence;
    });
    std::array<std::size_t, 4> class_counts{};
    std::vector<Detection> selected;
    for (const auto& detection : detections) {
        if (class_counts[detection.class_id] < 2) {
            selected.push_back(detection);
            ++class_counts[detection.class_id];
        }
    }
    return selected;
}

}

class ObjectPerceptionNode : public rclcpp::Node
{
public:
    ObjectPerceptionNode() : Node("object_perception")
    {
        const auto model_path = declare_parameter<std::string>("model_path", "");
        if (model_path.empty()) {
            throw std::invalid_argument("必须通过 model_path 指定 ONNX 模型路径。");
        }
        const auto device = declare_parameter<std::string>("inference_device", "cuda");
        object_detector::DetectorOptions detector_options;
        if (device == "cuda") {
            detector_options.device = object_detector::InferenceDevice::kCuda;
        } else if (device == "cpu") {
            detector_options.device = object_detector::InferenceDevice::kCpu;
        } else {
            throw std::invalid_argument("inference_device 只支持 cuda 或 cpu。");
        }
        detector_options.device_id = declare_parameter<int>("gpu_device_id", 0);
        detector_options.confidence_threshold = static_cast<float>(
            declare_parameter<double>("confidence_threshold", 0.25));
        visualization_enabled_.store(declare_parameter<bool>("enable_visualization", true));
        const double visualization_fps = declare_parameter<double>("visualization_max_fps", 30.0);
        if (!std::isfinite(visualization_fps) || visualization_fps <= 0.0) {
            throw std::invalid_argument("visualization_max_fps 必须是有限正数。");
        }
        render_interval_ = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / visualization_fps));
        const auto camera_prefix = declare_parameter<std::string>(
            "camera_topic_prefix", "/camera/camera");
        const double synchronization_s = declare_parameter<double>(
            "maximum_stamp_difference_s", 0.02);

        pose_estimator_ = std::make_unique<object_pose::CubePoseEstimator>(pose_options());
        tracker_ = std::make_unique<object_pose::ObjectTracker>(tracker_options());
        detector_ = std::make_unique<object_detector::YoloDetector>(model_path, detector_options);
        objects_publisher_ = create_publisher<object_interfaces::msg::ObjectArray>(
            "objects", rclcpp::QoS(1).reliable());
        receiver_ = std::make_unique<CameraReceiver>(
            *this, camera_prefix, synchronization_s,
            [this](CameraFrame frame) { submit_frame(std::move(frame)); });
        worker_ = std::thread([this]() { process_frames(); });
        RCLCPP_INFO(get_logger(), "检测模型已加载，设备 %s，等待相机帧。", device.c_str());
    }

    ~ObjectPerceptionNode() override
    {
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            stopping_ = true;
            pending_frame_.reset();
        }
        frame_condition_.notify_one();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    bool visualization_enabled() const
    {
        return visualization_enabled_.load();
    }

    void disable_visualization()
    {
        visualization_enabled_.store(false);
        std::lock_guard<std::mutex> lock(visualization_mutex_);
        latest_visualization_.release();
    }

    cv::Mat take_visualization()
    {
        std::lock_guard<std::mutex> lock(visualization_mutex_);
        cv::Mat image = std::move(latest_visualization_);
        return image;
    }

private:
    object_pose::PoseEstimatorOptions pose_options()
    {
        object_pose::PoseEstimatorOptions options;
        options.plane_distance_threshold_m = declare_parameter<double>(
            "pose.plane_distance_threshold_m", options.plane_distance_threshold_m);
        options.face_extent_tolerance_m = declare_parameter<double>(
            "pose.face_extent_tolerance_m", options.face_extent_tolerance_m);
        options.center_consistency_tolerance_m = declare_parameter<double>(
            "pose.center_consistency_tolerance_m", options.center_consistency_tolerance_m);
        options.adjacent_normal_tolerance_rad = declare_parameter<double>(
            "pose.adjacent_normal_tolerance_rad", options.adjacent_normal_tolerance_rad);
        const auto point_count = [this](const std::string& name, std::size_t default_value) {
            const int value = declare_parameter<int>(name, static_cast<int>(default_value));
            if (value <= 0) {
                throw std::invalid_argument(name + " 必须是正整数。");
            }
            return static_cast<std::size_t>(value);
        };
        options.minimum_plane_points = point_count(
            "pose.minimum_plane_points", options.minimum_plane_points);
        options.maximum_ransac_points = point_count(
            "pose.maximum_ransac_points", options.maximum_ransac_points);
        options.ransac_iterations = point_count(
            "pose.ransac_iterations", options.ransac_iterations);
        options.maximum_plane_candidates = point_count(
            "pose.maximum_plane_candidates", options.maximum_plane_candidates);
        return options;
    }

    object_pose::TrackerOptions tracker_options()
    {
        object_pose::TrackerOptions options;
        options.measurement_stddev_m = declare_parameter<double>(
            "tracking.measurement_stddev_m", options.measurement_stddev_m);
        options.acceleration_stddev_m_s2 = declare_parameter<double>(
            "tracking.acceleration_stddev_m_s2", options.acceleration_stddev_m_s2);
        options.association_distance_m = declare_parameter<double>(
            "tracking.association_distance_m", options.association_distance_m);
        options.missed_timeout_s = declare_parameter<double>(
            "tracking.missed_timeout_s", options.missed_timeout_s);
        options.yaw_smoothing_time_s = declare_parameter<double>(
            "tracking.yaw_smoothing_time_s", options.yaw_smoothing_time_s);
        return options;
    }

    void submit_frame(CameraFrame frame)
    {
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            if (stopping_) {
                return;
            }
            // 运动相机不处理排队的旧图；正在处理的帧保持不变。
            if (pending_frame_) {
                ++replaced_frames_;
            }
            pending_frame_ = std::move(frame);
        }
        frame_condition_.notify_one();
    }

    std::vector<object_pose::ObjectObservation> estimate_observations(
        const CameraFrame& frame,
        const std::vector<Detection>& detections) const
    {
        const auto clouds = roi_point_cloud_.extract(frame, detections);
        std::vector<object_pose::ObjectObservation> observations;
        for (std::size_t index = 0; index < detections.size(); ++index) {
            const auto pose = pose_estimator_->estimate(clouds[index]);
            if (!pose.position_valid) {
                continue;
            }
            const auto& detection = detections[index];
            observations.push_back({
                detection.class_id, detection.confidence, pose.center_m,
                pose.yaw_rad, pose.yaw_valid, index});
        }
        return observations;
    }

    void publish_objects(
        const CameraFrame& frame,
        const std::vector<TrackedObject>& tracked_objects)
    {
        object_interfaces::msg::ObjectArray message;
        message.stamp = frame.color->header.stamp;
        message.objects.reserve(tracked_objects.size());
        for (const auto& tracked : tracked_objects) {
            const auto& observation = tracked.observation;
            object_interfaces::msg::Object object;
            object.class_id = observation.class_id;
            object.track_id = tracked.track_id;
            object.confidence = observation.confidence;
            object.position.x = observation.center_m.x();
            object.position.y = observation.center_m.y();
            object.position.z = observation.center_m.z();
            object.yaw = observation.yaw_rad;
            object.yaw_valid = observation.yaw_valid;
            message.objects.push_back(std::move(object));
            RCLCPP_DEBUG(
                get_logger(), "类别 %u，ID %u，位置 (%.3f, %.3f, %.3f) m，yaw 有效 %d。",
                static_cast<unsigned int>(observation.class_id), tracked.track_id,
                observation.center_m.x(), observation.center_m.y(), observation.center_m.z(),
                static_cast<int>(observation.yaw_valid));
        }
        objects_publisher_->publish(message);
    }

    void render_result(
        const cv::Mat& image,
        const std::vector<Detection>& detections,
        const std::vector<TrackedObject>& tracked_objects,
        const object_visualization::FrameStatistics& statistics)
    {
        const auto now = Clock::now();
        if (!visualization_enabled() || now < next_render_time_) {
            return;
        }
        next_render_time_ = now + render_interval_;
        std::vector<object_visualization::DisplayObject> displayed(detections.size());
        for (std::size_t index = 0; index < detections.size(); ++index) {
            displayed[index].class_id = detections[index].class_id;
            displayed[index].confidence = detections[index].confidence;
            displayed[index].bbox = detections[index].bbox;
        }
        for (const auto& tracked : tracked_objects) {
            const auto& observation = tracked.observation;
            auto& object = displayed[observation.detection_index];
            object.track_id = tracked.track_id;
            object.center_m = cv::Point3d(
                observation.center_m.x(), observation.center_m.y(), observation.center_m.z());
            object.yaw_rad = observation.yaw_rad;
            object.position_valid = true;
            object.yaw_valid = observation.yaw_valid;
        }
        try {
            auto rendered = object_visualization::Visualizer::render(image, displayed, statistics);
            std::lock_guard<std::mutex> lock(visualization_mutex_);
            latest_visualization_ = std::move(rendered);
        } catch (const std::exception& error) {
            disable_visualization();
            RCLCPP_ERROR(get_logger(), "绘图已停用：%s", error.what());
        }
    }

    void process_frame(const CameraFrame& frame)
    {
        const auto started = Clock::now();
        const auto color = cv_bridge::toCvShare(frame.color, sensor_msgs::image_encodings::BGR8);
        const auto detections = select_candidates(detector_->detect(color->image));
        const auto observations = estimate_observations(frame, detections);
        const auto tracked = tracker_->update(
            rclcpp::Time(frame.color->header.stamp).seconds(), observations);
        publish_objects(frame, tracked);
        const auto completed = Clock::now();
        const double processing_ms =
            std::chrono::duration<double, std::milli>(completed - started).count();
        ++completed_frames_;
        const double elapsed_s = std::chrono::duration<double>(completed - fps_epoch_).count();
        if (elapsed_s >= 1.0) {
            processed_fps_ = completed_frames_ / elapsed_s;
            RCLCPP_INFO(
                get_logger(), "实际处理 %.1f FPS，本帧 %.1f ms，有效目标 %zu，替换待处理帧 %llu。",
                processed_fps_, processing_ms, tracked.size(),
                static_cast<unsigned long long>(replaced_frames_.load()));
            completed_frames_ = 0;
            fps_epoch_ = completed;
        }
        render_result(color->image, detections, tracked,
            {processed_fps_, processing_ms, replaced_frames_.load()});
    }

    void process_frames()
    {
        fps_epoch_ = Clock::now();
        while (true) {
            CameraFrame frame;
            {
                std::unique_lock<std::mutex> lock(frame_mutex_);
                frame_condition_.wait(lock, [this]() { return stopping_ || pending_frame_; });
                if (stopping_) {
                    return;
                }
                frame = std::move(*pending_frame_);
                pending_frame_.reset();
            }
            try {
                process_frame(frame);
            } catch (const std::exception& error) {
                RCLCPP_ERROR_THROTTLE(
                    get_logger(), *get_clock(), 3000, "本帧处理失败：%s", error.what());
            }
        }
    }

    RoiPointCloud roi_point_cloud_;
    std::unique_ptr<object_detector::YoloDetector> detector_;
    std::unique_ptr<object_pose::CubePoseEstimator> pose_estimator_;
    std::unique_ptr<object_pose::ObjectTracker> tracker_;
    rclcpp::Publisher<object_interfaces::msg::ObjectArray>::SharedPtr objects_publisher_;
    std::unique_ptr<CameraReceiver> receiver_;
    std::mutex frame_mutex_;
    std::condition_variable frame_condition_;
    std::optional<CameraFrame> pending_frame_;
    bool stopping_{false};
    std::atomic<std::uint64_t> replaced_frames_{0};
    std::atomic<bool> visualization_enabled_{true};
    std::mutex visualization_mutex_;
    cv::Mat latest_visualization_;
    Clock::time_point next_render_time_{};
    Clock::duration render_interval_{};
    Clock::time_point fps_epoch_{};
    std::uint64_t completed_frames_{0};
    double processed_fps_{0.0};
    std::thread worker_;
};

}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<object_camera::ObjectPerceptionNode>();
        object_visualization::Visualizer visualizer;
        if (node->visualization_enabled() && std::getenv("DISPLAY") == nullptr &&
            std::getenv("WAYLAND_DISPLAY") == nullptr) {
            node->disable_visualization();
            RCLCPP_WARN(node->get_logger(), "没有桌面显示会话，窗口已停用。");
        }
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        while (rclcpp::ok()) {
            executor.spin_some(std::chrono::milliseconds(2));
            if (node->visualization_enabled()) {
                try {
                    if (!visualizer.show(node->take_visualization())) {
                        node->disable_visualization();
                        RCLCPP_INFO(node->get_logger(), "窗口已关闭，识别继续运行。");
                    }
                } catch (const cv::Exception& error) {
                    node->disable_visualization();
                    RCLCPP_ERROR(node->get_logger(), "窗口已停用：%s", error.what());
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        executor.remove_node(node);
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("object_perception"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
