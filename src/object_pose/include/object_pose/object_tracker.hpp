#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace object_pose
{

struct BoundingBox
{
    double x_px{0.0};
    double y_px{0.0};
    double width_px{0.0};
    double height_px{0.0};
};

struct ObjectObservation
{
    std::uint8_t class_id{0};
    float confidence{0.0F};
    BoundingBox bbox;
    Eigen::Vector3d center_m{Eigen::Vector3d::Zero()};
    double yaw_rad{0.0};
    bool position_valid{false};
    bool yaw_valid{false};

    // 调用方据此找回原检测框；跟踪器不依赖图像类型。
    std::size_t detection_index{0};
};

struct TrackedObject
{
    std::uint32_t track_id{0};
    ObjectObservation observation;
};

struct TrackerOptions
{
    double measurement_stddev_m{0.02};
    double acceleration_stddev_m_s2{1.0};
    double association_iou_threshold{0.2};
    double missed_timeout_s{0.3};
    double yaw_smoothing_time_s{0.08};
};

class ObjectTracker
{
public:
    explicit ObjectTracker(const TrackerOptions& options = {});

    // 主处理线程每个有效帧调用一次，包括无目标帧。时间必须严格递增。
    // 检测框使用原 RGB 像素；每类每帧最多两个观测，位置无效时也需传入。
    // 有效位置在深度光学系中，单位 m；位置无效时忽略坐标和 yaw 数值。
    // 返回本帧匹配或新建的目标及各自有效标记；漏检预测不返回。
    std::vector<TrackedObject> update(
        double timestamp_s,
        const std::vector<ObjectObservation>& observations);

private:
    using State = Eigen::Matrix<double, 6, 1>;
    using Covariance = Eigen::Matrix<double, 6, 6>;

    struct Track
    {
        std::uint32_t id{0};
        std::uint8_t class_id{0};
        BoundingBox bbox;
        State state{State::Zero()};
        Covariance covariance{Covariance::Identity()};
        double last_seen_s{0.0};
        double last_position_update_s{-1.0};
        double last_yaw_update_s{0.0};
        double yaw_rad{0.0};
        bool yaw_valid{false};
    };

    void validate_observations(
        const std::vector<ObjectObservation>& observations) const;
    void predict(Track& track, double elapsed_s) const;
    void initialize_position(
        Track& track, const ObjectObservation& observation, double timestamp_s) const;
    void correct(Track& track, const ObjectObservation& observation, double timestamp_s);
    Track make_track(const ObjectObservation& observation, double timestamp_s);
    std::vector<int> associate(
        const std::vector<ObjectObservation>& observations) const;

    TrackerOptions options_;
    std::vector<Track> tracks_;
    std::uint64_t next_id_{1};
    double previous_timestamp_s_{-1.0};
};

}
