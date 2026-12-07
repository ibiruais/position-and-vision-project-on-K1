#include "impl.h"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <loguru.hpp>
#include <opencv2/opencv.hpp>
#include <stdexcept>

#include "robot_time.h"

namespace {

bool ends_with(const std::string& value, const std::string& suffix) {
    return value.size() >= suffix.size() &&
           value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
}

}  // namespace

YoloV8DetectorORT::YoloV8DetectorORT(const std::string& path, const float& conf)
    : booster_vision::YoloV8Detector(path, conf) {
    Init(path);
}

YoloV8DetectorORT::~YoloV8DetectorORT() = default;

void YoloV8DetectorORT::Init(std::string model_path) {
    // The deployment path differs between the Studio container and a real
    // robot, so HYWK_DET_MODEL always wins.
    if (const char* env_model = getenv("HYWK_DET_MODEL"); env_model && *env_model) {
        model_path_ = env_model;
    } else {
        model_path_ = model_path;
    }

    if (!ends_with(model_path_, ".onnx")) {
        throw std::runtime_error("incorrect model name (expected .onnx): " + model_path_);
    }

    Ort::SessionOptions options;
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    // One inference per frame; keeping threads low avoids oversubscription with
    // the rest of the vision pipeline.
    if (const char* threads = getenv("HYWK_ORT_THREADS"); threads && *threads) {
        options.SetIntraOpNumThreads(std::atoi(threads));
    } else {
        options.SetIntraOpNumThreads(4);
    }

    session_ = Ort::Session(env_, model_path_.c_str(), options);

    Ort::AllocatorWithDefaultOptions allocator;
    if (session_.GetInputCount() != 1 || session_.GetOutputCount() != 1) {
        throw std::runtime_error("expected exactly one model input and output");
    }

    // Keep the names alive for the lifetime of the session (Run takes char*).
    auto input_name = session_.GetInputNameAllocated(0, allocator);
    auto output_name = session_.GetOutputNameAllocated(0, allocator);
    input_names_.clear();
    output_names_.clear();
    input_names_.push_back(input_name.release());
    output_names_.push_back(output_name.release());

    input_shape_ = session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    output_shape_ = session_.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();

    if (input_shape_.size() != 4 || input_shape_[1] != 3) {
        throw std::runtime_error("model input is not [1,3,H,W]");
    }

    std::cout << "YoloV8DetectorORT: model " << model_path_ << "\n  input " << input_shape_[0]
              << "x" << input_shape_[1] << "x" << input_shape_[2] << "x" << input_shape_[3]
              << "\n  output " << output_shape_[0] << "x" << output_shape_[1] << "x"
              << output_shape_[2] << std::endl;
    LOG_F(INFO, "YoloV8DetectorORT: model %s, input %dx%dx%dx%d", model_path_.c_str(),
          (int)input_shape_[0], (int)input_shape_[1], (int)input_shape_[2],
          (int)input_shape_[3]);

    input_buff_.assign(static_cast<size_t>(input_shape_[0] * input_shape_[1] *
                                           input_shape_[2] * input_shape_[3]),
                       0.f);
    output_buff_.assign(static_cast<size_t>(output_shape_[0] * output_shape_[1] *
                                            output_shape_[2]),
                        0.f);
}

booster_vision::Detections YoloV8DetectorORT::proceed(uint8_t* img_raw) {
    cv::Mat img = cv::Mat(CAMERA_HEIGHT, CAMERA_WIDTH, CV_8UC4, img_raw);

    std::vector<booster_vision::DetectionRes> det_res = Inference(img);
    booster_vision::Detections detections;

    for (auto& res : det_res) {
        switch (res.class_id) {
            case 0: detections.ball.push_back(res); break;
            case 1: detections.goalpost.push_back(res); break;
            case 2: detections.person.push_back(res); break;
            case 3: detections.lcross.push_back(res); break;
            case 4: detections.tcross.push_back(res); break;
            case 5: detections.xcross.push_back(res); break;
            case 6: detections.penaltypoint.push_back(res); break;
            case 7: detections.opponent.push_back(res); break;
            case 8: detections.brmarker.push_back(res); break;
        }
    }
    return detections;
}

std::vector<booster_vision::DetectionRes> YoloV8DetectorORT::Inference(const cv::Mat& img) {
    static int inference_count = 0;
    static int64_t preprocess_time_acc = 0;
    static int64_t inference_exec_time_acc = 0;
    static int64_t postprocess_time_acc = 0;
    static int64_t total_time_acc = 0;
    static int64_t last_inference_log_time = time_us();

    int64_t total_start_time = time_us();
    std::vector<float> factors;
    int64_t start_time = time_us();
    if (!PreProcess(img, factors)) {
        return {};
    }
    preprocess_time_acc += time_us() - start_time;

    start_time = time_us();
    std::array<int64_t, 4> shape{input_shape_[0], input_shape_[1], input_shape_[2],
                                 input_shape_[3]};
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            memory_info_, input_buff_.data(), input_buff_.size(), shape.data(), shape.size());

    std::vector<Ort::Value> outputs;
    try {
        outputs = session_.Run(Ort::RunOptions{nullptr}, input_names_.data(), &input_tensor, 1,
                               output_names_.data(), 1);
    } catch (const Ort::Exception& e) {
        LOG_F(ERROR, "YoloV8DetectorORT: inference failed: %s", e.what());
        return {};
    }
    inference_exec_time_acc += time_us() - start_time;

    const float* out = outputs[0].GetTensorData<float>();
    std::memcpy(output_buff_.data(), out, output_buff_.size() * sizeof(float));

    img_width_ = img.cols;
    img_height_ = img.rows;
    start_time = time_us();
    std::vector<booster_vision::DetectionRes> results = PostProcess(factors);
    postprocess_time_acc += time_us() - start_time;

    total_time_acc += time_us() - total_start_time;

    inference_count++;
    int64_t now = time_us();
    if (now - last_inference_log_time > 1'000'000) {
        if (inference_count > 0) {
            LOG_F(1,
                  "yolov8-ort avg times (ms): total: %.2f, preprocess: %.2f, inference_exec: "
                  "%.2f, postprocess: %.2f, fps: %d",
                  total_time_acc / (float)inference_count / 1000.f,
                  preprocess_time_acc / (float)inference_count / 1000.f,
                  inference_exec_time_acc / (float)inference_count / 1000.f,
                  postprocess_time_acc / (float)inference_count / 1000.f, inference_count);
        }
        last_inference_log_time += 1'000'000;
        inference_count = 0;
        preprocess_time_acc = 0;
        inference_exec_time_acc = 0;
        postprocess_time_acc = 0;
        total_time_acc = 0;
    }

    return results;
}

void YoloV8DetectorORT::DebugDumpOutput(const cv::Mat& img, const std::string& path) {
    std::vector<float> factors;
    if (!PreProcess(img, factors)) {
        return;
    }
    std::array<int64_t, 4> shape{input_shape_[0], input_shape_[1], input_shape_[2],
                                 input_shape_[3]};
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            memory_info_, input_buff_.data(), input_buff_.size(), shape.data(), shape.size());
    auto outputs = session_.Run(Ort::RunOptions{nullptr}, input_names_.data(), &input_tensor, 1,
                                output_names_.data(), 1);
    std::ofstream bin(path, std::ios::binary);
    bin.write(reinterpret_cast<const char*>(input_buff_.data()),
              static_cast<std::streamsize>(input_buff_.size() * sizeof(float)));
    bin.write(reinterpret_cast<const char*>(outputs[0].GetTensorData<float>()),
              static_cast<std::streamsize>(output_buff_.size() * sizeof(float)));
    std::cerr << "dumped tensor+output0 to " << path << "\n";
}

bool YoloV8DetectorORT::PreProcess(const cv::Mat& img, std::vector<float>& factors) {
    if (img.cols != 1280 || img.rows > 800) {
        LOG_F(ERROR, "Image size is not 1280x<=800, but %dx%d", img.cols, img.rows);
        exit(1);
    }
    if (img.channels() != 4) {
        LOG_F(ERROR, "Image channels is not 4, but %d", img.channels());
        exit(1);
    }

    const int target_w = static_cast<int>(input_shape_[3]);
    const int target_h = static_cast<int>(input_shape_[2]);

    const int src_w = img.cols;
    const int src_h = img.rows;

    // 2x2 box downscale of 1280x720 gives 640x360; the 640x640 network input is
    // filled top-aligned, the remaining rows stay zero (calloc'ed buffer).
    const int new_w = 640;
    const int new_h = 400;

    factors.clear();
    factors.emplace_back(static_cast<float>(src_w) / new_w);
    factors.emplace_back(static_cast<float>(new_h * 2) / new_h);

    float* r_plane = input_buff_.data();
    float* g_plane = input_buff_.data() + target_w * target_h;
    float* b_plane = input_buff_.data() + 2 * target_w * target_h;

    const uchar* src_data = img.data;

    for (int y = 0; y < new_h; ++y) {
        for (int x = 0; x < new_w; ++x) {
            const int src_x = x * 2;
            const int src_y = y * 2;
            const int dst_idx = y * target_w + x;

            // Original code compared src_y against CAMERA_WIDTH, which reads
            // rows 720..799 of the 1280x720 frame (data_yuv garbage).  Compare
            // against the image height and zero-fill instead.
            if (src_y + 1 >= src_h || src_x + 1 >= src_w) {
                r_plane[dst_idx] = 0;
                g_plane[dst_idx] = 0;
                b_plane[dst_idx] = 0;
                continue;
            }

            const uchar* p1 = src_data + (src_y * src_w + src_x) * 4;
            const uchar* p2 = src_data + (src_y * src_w + src_x + 1) * 4;
            const uchar* p3 = src_data + ((src_y + 1) * src_w + src_x) * 4;
            const uchar* p4 = src_data + ((src_y + 1) * src_w + src_x + 1) * 4;

            // data_bgra is BGRA.
            float b_avg = ((p1[0] >> 2) + (p2[0] >> 2) + (p3[0] >> 2) + (p4[0] >> 2));
            float g_avg = ((p1[1] >> 2) + (p2[1] >> 2) + (p3[1] >> 2) + (p4[1] >> 2));
            float r_avg = ((p1[2] >> 2) + (p2[2] >> 2) + (p3[2] >> 2) + (p4[2] >> 2));

#ifdef DETECTOR_INPUT_RGB
            // The training pipeline (Ultralytics) saw RGB.  The original
            // TensorRT backend wrote B into the first plane by mistake.
            r_plane[dst_idx] = r_avg * (1.f / 255.f);
            g_plane[dst_idx] = g_avg * (1.f / 255.f);
            b_plane[dst_idx] = b_avg * (1.f / 255.f);
#else
            r_plane[dst_idx] = b_avg * (1.f / 255.f);
            g_plane[dst_idx] = g_avg * (1.f / 255.f);
            b_plane[dst_idx] = r_avg * (1.f / 255.f);
#endif
        }
    }

    return true;
}

std::vector<booster_vision::DetectionRes> YoloV8DetectorORT::PostProcess(
        const std::vector<float>& factors) {
    // Verbatim copy of YoloV8DetectorTRT::PostProcess (confidence 0.2, separate
    // ball NMS, NMS 0.25/0.4, boxes smaller than 3 px dropped).
    const int outputSize = static_cast<int>(output_shape_[1]);
    cv::Mat outputs(outputSize, 8400, CV_32F, output_buff_.data());

    std::vector<int> class_ids;
    std::vector<float> confidences;
    std::vector<cv::Rect> boxes;
    const int class_num = outputSize - 4;
    int rows = outputs.size[0];
    int dimensions = outputs.size[1];

    if (dimensions > rows) {
        rows = outputs.size[1];
        dimensions = outputs.size[0];

        outputs = outputs.reshape(1, dimensions);
        cv::transpose(outputs, outputs);
    }

    float* data = (float*)outputs.data;
    for (int i = 0; i < rows; ++i) {
        // Index the row explicitly.  The original TensorRT code advanced a
        // pointer with `data += dimensions` at the end of the loop body, but
        // several `continue` statements (out-of-range boxes) skip that
        // increment, so the parser desynchronises and silently drops half of
        // the detections on frames with edge-clipped boxes.
        float* row = data + static_cast<size_t>(i) * dimensions;
        float* classes_scores = row + 4;

        cv::Mat scores(1, class_num - 1, CV_32FC1, classes_scores + 1);
        cv::Point class_id;
        double maxClassScore;
        int ball_id = 0;
        double ballClassScore;

        ballClassScore = classes_scores[0];

        minMaxLoc(scores, 0, &maxClassScore, 0, &class_id);

        if (maxClassScore > confidence_) {
            float x = row[0];
            float y = row[1];
            float w = row[2];
            float h = row[3];

            int left = int((x - 0.5 * w) * factors[0]);
            int top = int((y - 0.5 * h) * factors[1]);

            int width = int(w * factors[0]);
            int height = int(h * factors[1]);

            if (left < 0 || left > img_width_ - 1)
                continue;
            if (top < 0 || top > img_height_ - 1)
                continue;

            int right = std::min(img_width_ - 1, left + width);
            int bottom = std::min(img_height_ - 1, top + height);
            width = right - left;
            height = bottom - top;
            if (width < 3 || height < 3)
                continue;

            boxes.push_back(cv::Rect(left, top, width, height));
            confidences.push_back(maxClassScore);
            class_ids.push_back(class_id.x + 1);
        }
        if (ballClassScore > confidence_) {
            float x = row[0];
            float y = row[1];
            float w = row[2];
            float h = row[3];

            int left = int((x - 0.5 * w) * factors[0]);
            int top = int((y - 0.5 * h) * factors[1]);

            int width = int(w * factors[0]);
            int height = int(h * factors[1]);

            if (left < 0 || left > img_width_ - 1)
                continue;
            if (top < 0 || top > img_height_ - 1)
                continue;

            int right = std::min(img_width_ - 1, left + width);
            int bottom = std::min(img_height_ - 1, top + height);
            width = right - left;
            height = bottom - top;
            if (width < 3 || height < 3)
                continue;

            boxes.push_back(cv::Rect(left, top, width, height));
            confidences.push_back(ballClassScore);
            class_ids.push_back(ball_id);
        }

    }

    std::vector<int> no_ball_nms_result;
    std::vector<int> ball_nms_result;
    std::vector<int> ball_class_ids;
    std::vector<float> ball_confidences;
    std::vector<cv::Rect> ball_boxes;
    std::vector<int> no_ball_class_ids;
    std::vector<float> no_ball_confidences;
    std::vector<cv::Rect> no_ball_boxes;

    for (size_t i = 0; i < class_ids.size(); ++i) {
        if (class_ids[i] == 0) {
            ball_class_ids.push_back(class_ids[i]);
            ball_confidences.push_back(confidences[i]);
            ball_boxes.push_back(boxes[i]);
        } else {
            no_ball_class_ids.push_back(class_ids[i]);
            no_ball_confidences.push_back(confidences[i]);
            no_ball_boxes.push_back(boxes[i]);
        }
    }

    cv::dnn::NMSBoxes(no_ball_boxes, no_ball_confidences, 0.25, 0.4, no_ball_nms_result);
    cv::dnn::NMSBoxes(ball_boxes, ball_confidences, 0.25, 0.4, ball_nms_result);

    std::vector<booster_vision::DetectionRes> detections{};
    for (unsigned long i = 0; i < no_ball_nms_result.size(); ++i) {
        int idx = no_ball_nms_result[i];
        booster_vision::DetectionRes result;
        result.class_id = no_ball_class_ids[idx];
        result.confidence = no_ball_confidences[idx];
        result.bbox = no_ball_boxes[idx];
        detections.push_back(result);
    }
    for (unsigned long i = 0; i < ball_nms_result.size(); ++i) {
        int idx = ball_nms_result[i];
        booster_vision::DetectionRes result;
        result.class_id = ball_class_ids[idx];
        result.confidence = ball_confidences[idx];
        result.bbox = ball_boxes[idx];
        detections.push_back(result);
    }
    return detections;
}
