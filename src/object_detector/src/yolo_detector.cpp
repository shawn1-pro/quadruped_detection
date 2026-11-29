#include "object_detector/yolo_detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>

#include <onnxruntime_cxx_api.h>
#include <opencv2/imgproc.hpp>

namespace object_detector
{
namespace
{

constexpr int kInputWidth = 640;
constexpr int kInputHeight = 640;
constexpr int kChannelCount = 3;
constexpr int kDetectionColumns = 6;
constexpr int kClassCount = 4;
constexpr std::array<std::int64_t, 4> kInputShape{
    1, kChannelCount, kInputHeight, kInputWidth};

struct PreparedImage
{
    std::vector<float> tensor_values;
    cv::Size original_size;
    double scale;
    int pad_left;
    int pad_top;
};

Ort::Session create_session(
    Ort::Env& environment,
    const std::string& model_path,
    const DetectorOptions& options)
{
    if (!std::isfinite(options.confidence_threshold) ||
        options.confidence_threshold < 0.0F ||
        options.confidence_threshold > 1.0F)
    {
        throw std::invalid_argument("confidence_threshold 必须位于 [0, 1]。");
    }

    Ort::SessionOptions session_options;
    session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

    switch (options.device)
    {
        case InferenceDevice::kCuda:
        {
            if (options.device_id < 0)
            {
                throw std::invalid_argument("CUDA device_id 不能为负数。");
            }
            const auto providers = Ort::GetAvailableProviders();
            if (std::find(
                    providers.begin(),
                    providers.end(),
                    "CUDAExecutionProvider") == providers.end())
            {
                throw std::runtime_error(
                    "当前 ONNX Runtime 不包含 CUDAExecutionProvider。");
            }

            OrtCUDAProviderOptions cuda_options{};
            cuda_options.device_id = options.device_id;
            session_options.AppendExecutionProvider_CUDA(cuda_options);
            break;
        }
        case InferenceDevice::kCpu:
            break;
        default:
            throw std::invalid_argument("不支持的推理设备。");
    }

    return Ort::Session(environment, model_path.c_str(), session_options);
}

void validate_model(const Ort::Session& session)
{
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
    {
        throw std::runtime_error("模型必须只有一个图像输入和一个检测输出。");
    }

    // 张量信息借用 TypeInfo 的资源，必须保留 TypeInfo 到校验结束。
    const auto input_type = session.GetInputTypeInfo(0);
    const auto output_type = session.GetOutputTypeInfo(0);
    if (input_type.GetONNXType() != ONNX_TYPE_TENSOR ||
        output_type.GetONNXType() != ONNX_TYPE_TENSOR)
    {
        throw std::runtime_error("模型输入和输出必须是张量。");
    }

    const auto input_info = input_type.GetTensorTypeAndShapeInfo();
    const auto input_shape = input_info.GetShape();
    if (input_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        input_shape.size() != kInputShape.size() ||
        !std::equal(input_shape.begin(), input_shape.end(), kInputShape.begin()))
    {
        throw std::runtime_error("模型输入必须是 FP32 [1, 3, 640, 640]。");
    }

    const auto output_info = output_type.GetTensorTypeAndShapeInfo();
    const auto output_shape = output_info.GetShape();
    if (output_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        output_shape.size() != 3 ||
        output_shape[0] != 1 ||
        output_shape[2] != kDetectionColumns)
    {
        throw std::runtime_error("模型输出必须是 FP32 [1, N, 6] 最终检测结果。");
    }
}

PreparedImage prepare_image(const cv::Mat& bgr_image)
{
    if (bgr_image.empty() || bgr_image.dims != 2 || bgr_image.type() != CV_8UC3)
    {
        throw std::invalid_argument("输入必须是非空二维 CV_8UC3 BGR 图像。");
    }

    const double scale = std::min(
        static_cast<double>(kInputWidth) / bgr_image.cols,
        static_cast<double>(kInputHeight) / bgr_image.rows);

    // 默认舍入模式下，半像素按就近偶数取整，与 Python round 保持一致。
    const int resized_width = std::max(
        1, static_cast<int>(std::nearbyint(bgr_image.cols * scale)));
    const int resized_height = std::max(
        1, static_cast<int>(std::nearbyint(bgr_image.rows * scale)));
    const int pad_left = (kInputWidth - resized_width) / 2;
    const int pad_top = (kInputHeight - resized_height) / 2;

    cv::Mat resized;
    cv::resize(
        bgr_image,
        resized,
        cv::Size(resized_width, resized_height),
        0.0,
        0.0,
        cv::INTER_LINEAR);

    cv::Mat padded(
        kInputHeight, kInputWidth, CV_8UC3, cv::Scalar(114, 114, 114));
    resized.copyTo(padded(cv::Rect(
        pad_left, pad_top, resized_width, resized_height)));

    cv::Mat rgb_image;
    cv::cvtColor(padded, rgb_image, cv::COLOR_BGR2RGB);
    cv::Mat normalized;
    rgb_image.convertTo(normalized, CV_32FC3, 1.0 / 255.0);

    const std::size_t plane_size = kInputWidth * kInputHeight;
    PreparedImage prepared{
        std::vector<float>(kChannelCount * plane_size),
        bgr_image.size(),
        scale,
        pad_left,
        pad_top};
    std::array<cv::Mat, kChannelCount> channels;
    for (std::size_t channel = 0; channel < channels.size(); ++channel)
    {
        channels[channel] = cv::Mat(
            kInputHeight,
            kInputWidth,
            CV_32F,
            prepared.tensor_values.data() + channel * plane_size);
    }
    cv::split(normalized, channels.data());
    return prepared;
}

std::optional<Detection> decode_detection(
    const float* row,
    const PreparedImage& prepared,
    float confidence_threshold)
{
    const float confidence = row[4];
    if (!std::isfinite(confidence) || confidence < 0.0F || confidence > 1.0F)
    {
        throw std::runtime_error("模型输出的检测置信度不在 [0, 1] 内。");
    }
    if (confidence < confidence_threshold)
    {
        return std::nullopt;
    }

    const float class_id = row[5];
    if (!std::isfinite(class_id) || class_id < 0.0F ||
        class_id >= kClassCount || class_id != std::floor(class_id))
    {
        throw std::runtime_error("模型输出的类别必须是整数 0、1、2 或 3。");
    }
    if (!std::all_of(row, row + 4, [](float value) {
            return std::isfinite(value);
        }))
    {
        throw std::runtime_error("模型输出的检测框包含非有限坐标。");
    }

    const double left = std::clamp(
        (row[0] - prepared.pad_left) / prepared.scale,
        0.0,
        static_cast<double>(prepared.original_size.width));
    const double top = std::clamp(
        (row[1] - prepared.pad_top) / prepared.scale,
        0.0,
        static_cast<double>(prepared.original_size.height));
    const double right = std::clamp(
        (row[2] - prepared.pad_left) / prepared.scale,
        0.0,
        static_cast<double>(prepared.original_size.width));
    const double bottom = std::clamp(
        (row[3] - prepared.pad_top) / prepared.scale,
        0.0,
        static_cast<double>(prepared.original_size.height));
    if (right <= left || bottom <= top)
    {
        return std::nullopt;
    }

    return Detection{
        static_cast<std::uint8_t>(class_id),
        confidence,
        cv::Rect2f(
            static_cast<float>(left),
            static_cast<float>(top),
            static_cast<float>(right - left),
            static_cast<float>(bottom - top))};
}

std::vector<Detection> decode_output(
    const Ort::Value& output,
    const PreparedImage& prepared,
    float confidence_threshold)
{
    const auto output_info = output.GetTensorTypeAndShapeInfo();
    const auto output_shape = output_info.GetShape();
    if (output_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        output_shape.size() != 3 ||
        output_shape[0] != 1 ||
        output_shape[1] < 0 ||
        output_shape[2] != kDetectionColumns)
    {
        throw std::runtime_error("实际推理输出不符合 FP32 [1, N, 6] 约定。");
    }

    const float* rows = output.GetTensorData<float>();
    const auto row_count = static_cast<std::size_t>(output_shape[1]);
    std::vector<Detection> detections;
    detections.reserve(row_count);
    for (std::size_t row_index = 0; row_index < row_count; ++row_index)
    {
        const auto detection = decode_detection(
            rows + row_index * kDetectionColumns, prepared, confidence_threshold);
        if (detection)
        {
            detections.push_back(*detection);
        }
    }
    return detections;
}

}

struct YoloDetector::Impl
{
    Ort::Env environment;
    Ort::Session session;
    std::string input_name;
    std::string output_name;
    float confidence_threshold;

    Impl(const std::string& model_path, const DetectorOptions& options)
        : environment(ORT_LOGGING_LEVEL_WARNING, "object_detector"),
          session(create_session(environment, model_path, options)),
          confidence_threshold(options.confidence_threshold)
    {
        validate_model(session);
        Ort::AllocatorWithDefaultOptions allocator;
        input_name = session.GetInputNameAllocated(0, allocator).get();
        output_name = session.GetOutputNameAllocated(0, allocator).get();
    }

    std::vector<Detection> detect(const cv::Mat& bgr_image)
    {
        auto prepared = prepare_image(bgr_image);
        const auto memory_info = Ort::MemoryInfo::CreateCpu(
            OrtArenaAllocator, OrtMemTypeDefault);
        auto input_tensor = Ort::Value::CreateTensor<float>(
            memory_info,
            prepared.tensor_values.data(),
            prepared.tensor_values.size(),
            kInputShape.data(),
            kInputShape.size());
        const std::array<const char*, 1> input_names{input_name.c_str()};
        const std::array<const char*, 1> output_names{output_name.c_str()};

        auto outputs = session.Run(
            Ort::RunOptions{nullptr},
            input_names.data(),
            &input_tensor,
            1,
            output_names.data(),
            1);
        return decode_output(outputs.front(), prepared, confidence_threshold);
    }
};

YoloDetector::YoloDetector(
    const std::string& model_path,
    const DetectorOptions& options)
    : impl_(std::make_unique<Impl>(model_path, options))
{
}

YoloDetector::~YoloDetector() = default;

std::vector<Detection> YoloDetector::detect(const cv::Mat& bgr_image)
{
    return impl_->detect(bgr_image);
}

}
