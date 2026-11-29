#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace object_detector
{

enum class InferenceDevice
{
    kCuda,
    kCpu,
};

struct DetectorOptions
{
    InferenceDevice device{InferenceDevice::kCuda};
    int device_id{0};
    float confidence_threshold{0.25F};
};

struct Detection
{
    std::uint8_t class_id;
    float confidence;

    // 原图像素坐标下的左上角、宽和高，已裁剪至图像范围。
    cv::Rect2f bbox;
};

class YoloDetector
{
public:
    // 加载一次模型；CUDA 不可用或模型不符合约定时抛出异常。
    explicit YoloDetector(
        const std::string& model_path,
        const DetectorOptions& options = {});
    ~YoloDetector();

    YoloDetector(const YoloDetector&) = delete;
    YoloDetector& operator=(const YoloDetector&) = delete;

    // 接入层同步传入非空二维 CV_8UC3 BGR 图像，并保留对应的采集时间。
    // 返回值独立持有检测数据；无目标时返回空列表，推理失败时抛出异常。
    std::vector<Detection> detect(const cv::Mat& bgr_image);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}
