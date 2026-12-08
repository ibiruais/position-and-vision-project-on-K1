#include "detector.h"

#include <cstdlib>
#include <filesystem>
#include <stdexcept>

#if defined(DETECTOR_BACKEND_ORT)
#include "ort/impl.h"
#elif defined(TRT_6_0)
#include "trt_6.0/impl.h"
#elif defined(TRT_6_2)
#include "trt_6.2/impl.h"
#endif

#include "config.h"

namespace booster_vision {

const std::vector<std::string> YoloV8Detector::kClassLabels{"Ball", "Goalpost", "Person", "LCross",
                                                            "TCross", "XCross", "PenaltyPoint", "Opponent", "BRMarker"};

std::shared_ptr<YoloV8Detector> YoloV8Detector::CreateYoloV8Detector() {
    VisionConfig config;
    try {
        std::string model_path = config.detection_model.model_path;
        if (const char* env_model = std::getenv("HYWK_DET_MODEL"); env_model && *env_model) {
            model_path = env_model;
        }
        float conf_thresh = config.detection_model.confidence_threshold;
        if (const char* env_conf = std::getenv("HYWK_DET_CONF"); env_conf && *env_conf) {
            conf_thresh = std::strtof(env_conf, nullptr);
        }

#if defined(DETECTOR_BACKEND_ORT)
        return std::shared_ptr<YoloV8Detector>(new YoloV8DetectorORT(model_path, conf_thresh));
#elif defined(TRT_6_0) || defined(TRT_6_2)
        return std::shared_ptr<YoloV8Detector>(new YoloV8DetectorTRT(model_path, conf_thresh));
#else
        std::cerr << "No detector backend compiled in" << std::endl;
        return nullptr;
#endif
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return nullptr;
    }
}


}
