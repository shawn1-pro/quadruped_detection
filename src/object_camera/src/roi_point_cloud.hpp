#pragma once

#include <optional>
#include <vector>

#include <object_detector/yolo_detector.hpp>

#include "camera_receiver.hpp"

namespace object_camera
{

class RoiPointCloud
{
public:
    // 主处理线程在检测后调用，返回顺序与 detections 一致。
    // 对检测框中央面积占 1/4、宽高各占 50% 的区域内有效映射点求均值。
    // 检测框使用 RGB 像素坐标；均值仍在原始深度光学系，单位 m。
    // 标定或编码不受支持时抛出异常，无有效深度时对应位置为 nullopt。
    std::vector<std::optional<cv::Point3d>> estimate_centers(
        const CameraFrame& frame,
        const std::vector<object_detector::Detection>& detections) const;
};

}
