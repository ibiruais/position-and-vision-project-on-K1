#pragma once

#include <onnxruntime_cxx_api.h>

#include <memory>
#include <string>
#include <vector>

#include "../detector.h"

/**
 * YOLOv8 detector on top of ONNX Runtime (CPU).
 *
 * Same interface as YoloV8DetectorTRT.  Differences:
 *  - the model is s1_720v2_best.onnx ([1,3,640,640] -> [1,13,8400]);
 *  - PreProcess feeds RGB (training used RGB) unless DETECTOR_INPUT_RGB is
 *    turned off, and it zero-fills rows outside the source image instead of
 *    reading past the buffer (the original `src_y >= CAMERA_WIDTH` bug);
 *  - PostProcess is a verbatim copy of the TensorRT implementation, so the
 *    thresholds and the separate ball NMS stay identical.
 */
class YoloV8DetectorORT : public booster_vision::YoloV8Detector {
public:
    YoloV8DetectorORT(const std::string& path, const float& conf);
    ~YoloV8DetectorORT() override;

    void Init(std::string model_path) override;
    std::vector<booster_vision::DetectionRes> Inference(const cv::Mat& img) override;
    booster_vision::Detections proceed(uint8_t* img_raw) override;

    // Test helper: run PreProcess + session.Run and write output0 to a .bin file.
    void DebugDumpOutput(const cv::Mat& img, const std::string& path);

private:
    bool PreProcess(const cv::Mat& img, std::vector<float>& factors);
    std::vector<booster_vision::DetectionRes> PostProcess(const std::vector<float>& factors);

    Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "hywk-yolov8"};
    Ort::Session session_{nullptr};
    Ort::MemoryInfo memory_info_{Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)};

    std::vector<const char*> input_names_{"images"};
    std::vector<const char*> output_names_{"output0"};
    std::vector<int64_t> input_shape_;
    std::vector<int64_t> output_shape_;

    std::vector<float> input_buff_;
    std::vector<float> output_buff_;

    int img_width_ = 0;
    int img_height_ = 0;
};
