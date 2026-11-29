#pragma once

#include <vector>

#include <object_detector/yolo_detector.hpp>
#include <object_pose/cube_pose_estimator.hpp>

#include "camera_receiver.hpp"

namespace object_camera
{

class RoiPointCloud
{
public:
    // 主处理线程在检测后调用，返回顺序与 detections 一致。
    // 检测框使用 RGB 像素坐标；返回点仍在原始深度光学系，单位 m。
    // 标定或编码不受支持时抛出异常，缺失深度只产生空点云。
    std::vector<object_pose::PointCloud> extract(
        const CameraFrame& frame,
        const std::vector<object_detector::Detection>& detections) const;
};

}
