#include "object_pose/object_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Cholesky>

namespace object_pose
{
namespace
{

constexpr double kHalfPi = 1.57079632679489661923;

double wrap_yaw(double angle_rad)
{
    return angle_rad - kHalfPi * std::floor((angle_rad + kHalfPi / 2.0) / kHalfPi);
}

double intersection_over_union(const BoundingBox& first, const BoundingBox& second)
{
    const double left_px = std::max(first.x_px, second.x_px);
    const double top_px = std::max(first.y_px, second.y_px);
    const double right_px = std::min(
        first.x_px + first.width_px, second.x_px + second.width_px);
    const double bottom_px = std::min(
        first.y_px + first.height_px, second.y_px + second.height_px);
    const double intersection_px2 =
        std::max(0.0, right_px - left_px) * std::max(0.0, bottom_px - top_px);
    const double union_px2 = first.width_px * first.height_px +
        second.width_px * second.height_px - intersection_px2;
    return intersection_px2 / union_px2;
}

}

ObjectTracker::ObjectTracker(const TrackerOptions& options) : options_(options)
{
    const std::array<double, 4> positive_options{
        options.measurement_stddev_m,
        options.acceleration_stddev_m_s2,
        options.missed_timeout_s,
        options.yaw_smoothing_time_s};
    for (const double value : positive_options) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("跟踪参数必须是有限正数。");
        }
    }
    if (!std::isfinite(options.association_iou_threshold) ||
        options.association_iou_threshold <= 0.0 || options.association_iou_threshold > 1.0) {
        throw std::invalid_argument("检测框关联 IoU 门限必须位于 (0, 1]。");
    }
}

void ObjectTracker::validate_observations(
    const std::vector<ObjectObservation>& observations) const
{
    std::array<std::size_t, 4> class_counts{};
    for (const auto& observation : observations) {
        const auto& box = observation.bbox;
        const bool invalid_box = !std::isfinite(box.x_px) || !std::isfinite(box.y_px) ||
            !std::isfinite(box.width_px) || !std::isfinite(box.height_px) ||
            box.width_px <= 0.0 || box.height_px <= 0.0;
        const bool invalid_position = observation.position_valid &&
            (!observation.center_m.allFinite() || observation.center_m.z() <= 0.0 ||
            (observation.yaw_valid && !std::isfinite(observation.yaw_rad)));
        if (observation.class_id >= class_counts.size() ||
            !std::isfinite(observation.confidence) || observation.confidence < 0.0F ||
            observation.confidence > 1.0F || invalid_box || invalid_position) {
            throw std::invalid_argument("跟踪观测包含无效类别、置信度、检测框或有效位姿。");
        }
        if (++class_counts[observation.class_id] > 2) {
            throw std::invalid_argument("每类每帧最多支持两个检测框观测。");
        }
    }
}

void ObjectTracker::predict(Track& track, double elapsed_s) const
{
    if (track.last_position_update_s < 0.0) {
        return;
    }
    Covariance transition = Covariance::Identity();
    transition.topRightCorner<3, 3>() = elapsed_s * Eigen::Matrix3d::Identity();
    Eigen::Matrix<double, 6, 3> acceleration;
    acceleration.topRows<3>() =
        0.5 * elapsed_s * elapsed_s * Eigen::Matrix3d::Identity();
    acceleration.bottomRows<3>() = elapsed_s * Eigen::Matrix3d::Identity();
    const double variance = std::pow(options_.acceleration_stddev_m_s2, 2);
    track.state = transition * track.state;
    track.covariance = transition * track.covariance * transition.transpose() +
        variance * acceleration * acceleration.transpose();
}

void ObjectTracker::initialize_position(
    Track& track,
    const ObjectObservation& observation,
    double timestamp_s) const
{
    track.state.setZero();
    track.state.head<3>() = observation.center_m;
    track.covariance.setIdentity();
    track.covariance.topLeftCorner<3, 3>() *=
        std::pow(options_.measurement_stddev_m, 2);
    track.last_position_update_s = timestamp_s;
    track.last_yaw_update_s = timestamp_s;
    track.yaw_valid = observation.yaw_valid;
    track.yaw_rad = observation.yaw_valid ? wrap_yaw(observation.yaw_rad) : 0.0;
}

void ObjectTracker::correct(
    Track& track,
    const ObjectObservation& observation,
    double timestamp_s)
{
    track.bbox = observation.bbox;
    track.last_seen_s = timestamp_s;
    if (!observation.position_valid) {
        return;
    }
    // 框持续可见时保留身份；三维测量久缺后恢复，不沿用过时的速度。
    if (track.last_position_update_s < 0.0 ||
        timestamp_s - track.last_position_update_s > options_.missed_timeout_s) {
        initialize_position(track, observation, timestamp_s);
        return;
    }
    const double variance = std::pow(options_.measurement_stddev_m, 2);
    const Eigen::Matrix3d innovation_covariance =
        track.covariance.topLeftCorner<3, 3>() + variance * Eigen::Matrix3d::Identity();
    const Eigen::Matrix<double, 6, 3> gain =
        innovation_covariance.ldlt().solve(track.covariance.topRows<3>()).transpose();
    track.state += gain * (observation.center_m - track.state.head<3>());
    Covariance residual = Covariance::Identity();
    residual.leftCols<3>() -= gain;
    track.covariance = residual * track.covariance * residual.transpose() +
        variance * gain * gain.transpose();

    if (observation.yaw_valid) {
        const double elapsed_s = timestamp_s - track.last_yaw_update_s;
        const double weight = 1.0 - std::exp(-elapsed_s / options_.yaw_smoothing_time_s);
        // 直接平均会在正负 45 度边界发生跳变，先求 90 度周期的角差。
        track.yaw_rad = track.yaw_valid ? wrap_yaw(
            track.yaw_rad + weight * wrap_yaw(observation.yaw_rad - track.yaw_rad)) :
            wrap_yaw(observation.yaw_rad);
        track.yaw_valid = true;
        track.last_yaw_update_s = timestamp_s;
    }
    track.last_position_update_s = timestamp_s;
}

ObjectTracker::Track ObjectTracker::make_track(
    const ObjectObservation& observation,
    double timestamp_s)
{
    if (next_id_ > std::numeric_limits<std::uint32_t>::max()) {
        throw std::overflow_error("跟踪编号已耗尽，请重新启动节点。");
    }
    Track track;
    track.id = static_cast<std::uint32_t>(next_id_++);
    track.class_id = observation.class_id;
    track.bbox = observation.bbox;
    track.last_seen_s = timestamp_s;
    if (observation.position_valid) {
        initialize_position(track, observation, timestamp_s);
    }
    return track;
}

std::vector<int> ObjectTracker::associate(
    const std::vector<ObjectObservation>& observations) const
{
    std::vector<int> result(observations.size(), -1);
    for (std::uint8_t class_id = 0; class_id < 4; ++class_id) {
        std::vector<std::size_t> indices;
        for (std::size_t index = 0; index < observations.size(); ++index) {
            if (observations[index].class_id == class_id) {
                indices.push_back(index);
            }
        }
        if (indices.empty()) {
            continue;
        }

        std::vector<int> assignment(indices.size(), -1);
        std::vector<int> best_assignment = assignment;
        std::vector<bool> used(tracks_.size(), false);
        int best_matches = -1;
        double best_overlap = -1.0;
        // 每类至多两个观测，枚举可直接求全局匹配，不引入额外求解库。
        const auto search = [&](const auto& self, std::size_t depth, int matches,
                                double overlap_sum) -> void {
            if (depth == indices.size()) {
                if (matches > best_matches ||
                    (matches == best_matches && overlap_sum > best_overlap)) {
                    best_matches = matches;
                    best_overlap = overlap_sum;
                    best_assignment = assignment;
                }
                return;
            }
            assignment[depth] = -1;
            self(self, depth + 1, matches, overlap_sum);
            for (std::size_t index = 0; index < tracks_.size(); ++index) {
                const auto& track = tracks_[index];
                if (used[index] || track.class_id != class_id) {
                    continue;
                }
                const double overlap = intersection_over_union(
                    track.bbox, observations[indices[depth]].bbox);
                if (overlap < options_.association_iou_threshold) {
                    continue;
                }
                used[index] = true;
                assignment[depth] = static_cast<int>(index);
                self(self, depth + 1, matches + 1, overlap_sum + overlap);
                used[index] = false;
            }
        };
        search(search, 0, 0, 0.0);
        for (std::size_t index = 0; index < indices.size(); ++index) {
            result[indices[index]] = best_assignment[index];
        }
    }
    return result;
}

std::vector<TrackedObject> ObjectTracker::update(
    double timestamp_s,
    const std::vector<ObjectObservation>& observations)
{
    if (!std::isfinite(timestamp_s) || timestamp_s < 0.0 ||
        timestamp_s <= previous_timestamp_s_) {
        throw std::invalid_argument("跟踪时间必须为非负有限值，并严格递增。");
    }
    validate_observations(observations);
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track& track) {
            return timestamp_s - track.last_seen_s > options_.missed_timeout_s;
        }),
        tracks_.end());
    const double elapsed_s = previous_timestamp_s_ < 0.0 ? 0.0 :
        timestamp_s - previous_timestamp_s_;
    for (auto& track : tracks_) {
        predict(track, elapsed_s);
    }
    const auto assignments = associate(observations);
    std::vector<TrackedObject> results;
    results.reserve(observations.size());
    for (std::size_t index = 0; index < observations.size(); ++index) {
        const auto& observation = observations[index];
        std::size_t track_index;
        if (assignments[index] < 0) {
            tracks_.push_back(make_track(observation, timestamp_s));
            track_index = tracks_.size() - 1;
        } else {
            track_index = static_cast<std::size_t>(assignments[index]);
            correct(tracks_[track_index], observation, timestamp_s);
        }
        const auto& track = tracks_[track_index];
        ObjectObservation filtered = observation;
        if (observation.position_valid) {
            filtered.center_m = track.state.head<3>();
        }
        filtered.yaw_valid = observation.position_valid && observation.yaw_valid;
        filtered.yaw_rad = filtered.yaw_valid ? track.yaw_rad : 0.0;
        results.push_back({track.id, filtered});
    }
    previous_timestamp_s_ = timestamp_s;
    return results;
}

}
