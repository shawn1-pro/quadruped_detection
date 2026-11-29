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

double elapsed_ms(Clock::time_point started, Clock::time_point completed)
{
    return std::chrono::duration<double, std::milli>(completed - started).count();
}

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
        display_interval_ = std::chrono::duration_cast<Clock::duration>(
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
        const auto now = Clock::now();
        if (now < next_display_time_) {
            return {};
        }
        std::lock_guard<std::mutex> lock(visualization_mutex_);
        if (latest_visualization_.empty()) {
            return {};
        }
        cv::Mat image = std::move(latest_visualization_);
        // 在窗口端限频，提前完成的结果先保留，避免在处理线程整帧跳过。
        if (next_display_time_ == Clock::time_point{} ||
            now - next_display_time_ >= display_interval_) {
            next_display_time_ = now + display_interval_;
        } else {
            next_display_time_ += display_interval_;
        }
        return image;
    }

    void record_visualization_shown()
    {
        displayed_frames_.fetch_add(1, std::memory_order_relaxed);
    }

private:
    struct PendingFrame
    {
        CameraFrame frame;
        Clock::time_point submitted_at;
    };

    struct FrameTimings
    {
        double detection_ms{0.0};
        double point_cloud_ms{0.0};
        double fitting_ms{0.0};
        double tracking_ms{0.0};
        double publishing_ms{0.0};
        double drawing_ms{0.0};
        double queue_wait_ms{0.0};
        double pipeline_ms{0.0};

        void add(const FrameTimings& frame)
        {
            detection_ms += frame.detection_ms;
            point_cloud_ms += frame.point_cloud_ms;
            fitting_ms += frame.fitting_ms;
            tracking_ms += frame.tracking_ms;
            publishing_ms += frame.publishing_ms;
            drawing_ms += frame.drawing_ms;
            queue_wait_ms += frame.queue_wait_ms;
            pipeline_ms += frame.pipeline_ms;
        }
    };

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
        options.association_iou_threshold = declare_parameter<double>(
            "tracking.association_iou_threshold", options.association_iou_threshold);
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
            pending_frame_ = PendingFrame{std::move(frame), Clock::now()};
        }
        frame_condition_.notify_one();
    }

    std::vector<object_pose::ObjectObservation> estimate_observations(
        const CameraFrame& frame,
        const std::vector<Detection>& detections,
        FrameTimings& timings) const
    {
        const auto started = Clock::now();
        const auto clouds = roi_point_cloud_.extract(frame, detections);
        const auto cloud_completed = Clock::now();
        timings.point_cloud_ms = elapsed_ms(started, cloud_completed);
        std::vector<object_pose::ObjectObservation> observations;
        observations.reserve(detections.size());
        // 深度无效时仍交给二维跟踪，ID 不随位姿失败而消失。
        for (std::size_t index = 0; index < detections.size(); ++index) {
            const auto pose = pose_estimator_->estimate(clouds[index]);
            const auto& detection = detections[index];
            object_pose::ObjectObservation observation;
            observation.class_id = detection.class_id;
            observation.confidence = detection.confidence;
            observation.bbox = {
                detection.bbox.x, detection.bbox.y,
                detection.bbox.width, detection.bbox.height};
            observation.center_m = pose.center_m;
            observation.position_valid = pose.position_valid;
            observation.yaw_rad = pose.yaw_rad;
            observation.yaw_valid = pose.yaw_valid;
            observation.detection_index = index;
            observations.push_back(std::move(observation));
        }
        timings.fitting_ms = elapsed_ms(cloud_completed, Clock::now());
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
            // 电控消息没有位置有效标志，只发布本帧有效位置。
            if (!observation.position_valid) {
                continue;
            }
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
        if (!visualization_enabled()) {
            return;
        }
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
            object.position_valid = observation.position_valid;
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

    void record_statistics(
        const FrameTimings& timings,
        std::size_t detection_count,
        std::size_t valid_count)
    {
        accumulated_timings_.add(timings);
        ++completed_frames_;
        const auto completed = Clock::now();
        const double elapsed_s = std::chrono::duration<double>(completed - fps_epoch_).count();
        if (elapsed_s < 1.0) {
            return;
        }

        const auto received = receiver_->statistics();
        const auto displayed_frames = displayed_frames_.load(std::memory_order_relaxed);
        processed_fps_ = completed_frames_ / elapsed_s;
        RCLCPP_INFO(
            get_logger(),
            "帧率 RGB %.1f / 深度 %.1f / 配对 %.1f / 接入 %.1f / 处理 %.1f FPS，"
            "窗口提交 %.1f FPS，"
            "替换待处理帧 %llu，检测框 %zu，有效目标 %zu。",
            (received.color_frames - previous_camera_statistics_.color_frames) / elapsed_s,
            (received.depth_frames - previous_camera_statistics_.depth_frames) / elapsed_s,
            (received.synchronized_pairs - previous_camera_statistics_.synchronized_pairs) /
                elapsed_s,
            (received.accepted_pairs - previous_camera_statistics_.accepted_pairs) / elapsed_s,
            processed_fps_,
            (displayed_frames - previous_displayed_frames_) / elapsed_s,
            static_cast<unsigned long long>(replaced_frames_.load()),
            detection_count, valid_count);
        const double frames = static_cast<double>(completed_frames_);
        RCLCPP_INFO(
            get_logger(),
            "阶段均值(ms)：检测 %.2f，点云 %.2f，拟合 %.2f，跟踪 %.2f，发布 %.2f，"
            "绘图 %.2f，队列等待 %.2f，处理 %.2f。",
            accumulated_timings_.detection_ms / frames,
            accumulated_timings_.point_cloud_ms / frames,
            accumulated_timings_.fitting_ms / frames,
            accumulated_timings_.tracking_ms / frames,
            accumulated_timings_.publishing_ms / frames,
            accumulated_timings_.drawing_ms / frames,
            accumulated_timings_.queue_wait_ms / frames,
            accumulated_timings_.pipeline_ms / frames);
        accumulated_timings_ = {};
        previous_camera_statistics_ = received;
        previous_displayed_frames_ = displayed_frames;
        completed_frames_ = 0;
        fps_epoch_ = completed;
    }

    void process_frame(const PendingFrame& pending)
    {
        const auto started = Clock::now();
        const auto& frame = pending.frame;
        FrameTimings timings;
        timings.queue_wait_ms = elapsed_ms(pending.submitted_at, started);
        const auto color = cv_bridge::toCvShare(frame.color, sensor_msgs::image_encodings::BGR8);
        const auto detections = select_candidates(detector_->detect(color->image));
        timings.detection_ms = elapsed_ms(started, Clock::now());
        const auto observations = estimate_observations(frame, detections, timings);
        const auto tracking_started = Clock::now();
        const auto tracked = tracker_->update(
            rclcpp::Time(frame.color->header.stamp).seconds(), observations);
        const auto tracking_completed = Clock::now();
        timings.tracking_ms = elapsed_ms(tracking_started, tracking_completed);
        publish_objects(frame, tracked);
        const auto completed = Clock::now();
        timings.publishing_ms = elapsed_ms(tracking_completed, completed);
        timings.pipeline_ms = elapsed_ms(started, completed);
        render_result(color->image, detections, tracked,
            {processed_fps_, timings.pipeline_ms, replaced_frames_.load()});
        timings.drawing_ms = elapsed_ms(completed, Clock::now());
        const auto valid_count = static_cast<std::size_t>(std::count_if(
            tracked.begin(), tracked.end(), [](const auto& object) {
                return object.observation.position_valid;
            }));
        record_statistics(timings, detections.size(), valid_count);
    }

    void process_frames()
    {
        fps_epoch_ = Clock::now();
        while (true) {
            PendingFrame pending;
            {
                std::unique_lock<std::mutex> lock(frame_mutex_);
                frame_condition_.wait(lock, [this]() { return stopping_ || pending_frame_; });
                if (stopping_) {
                    return;
                }
                pending = std::move(*pending_frame_);
                pending_frame_.reset();
            }
            try {
                process_frame(pending);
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
    std::optional<PendingFrame> pending_frame_;
    bool stopping_{false};
    std::atomic<std::uint64_t> replaced_frames_{0};
    std::atomic<bool> visualization_enabled_{true};
    std::atomic<std::uint64_t> displayed_frames_{0};
    std::mutex visualization_mutex_;
    cv::Mat latest_visualization_;
    Clock::time_point next_display_time_{};
    Clock::duration display_interval_{};
    Clock::time_point fps_epoch_{};
    std::uint64_t completed_frames_{0};
    double processed_fps_{0.0};
    CameraStatistics previous_camera_statistics_;
    std::uint64_t previous_displayed_frames_{0};
    FrameTimings accumulated_timings_;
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
                    const auto image = node->take_visualization();
                    if (!visualizer.show(image)) {
                        node->disable_visualization();
                        RCLCPP_INFO(node->get_logger(), "窗口已关闭，识别继续运行。");
                    } else if (!image.empty()) {
                        node->record_visualization_shown();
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
