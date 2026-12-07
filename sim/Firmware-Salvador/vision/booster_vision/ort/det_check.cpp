// Offline equivalence check for the ONNX Runtime detector backend.
//
// Loads s1_720v2_best.onnx through YoloV8DetectorORT (same PreProcess /
// PostProcess code the firmware uses) and writes one JSON line per image:
//
//   {"file": "...", "detections": [{"class_id": 0, "confidence": 0.83,
//                                   "x": 100, "y": 200, "w": 12, "h": 14}, ...]}
//
// sim/tools/det_compare.py runs the same model through firmware_equiv.py and
// compares classes and IoU.

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "impl.h"

namespace fs = std::filesystem;

namespace {

bool is_image(const fs::path& p) {
    std::string ext = p.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    return ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp";
}

std::string escape(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (c == '"' || c == '\\')
            out.push_back('\\');
        out.push_back(c);
    }
    return out;
}

void usage(const char* argv0) {
    std::cerr << "usage: " << argv0 << " MODEL.onnx IMAGE_DIR [--limit N] [--out FILE]\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        usage(argv[0]);
        return 1;
    }

    const std::string model = argv[1];
    const fs::path image_dir = argv[2];
    int limit = -1;
    std::string out_path;
    std::string dump_output;

    for (int i = 3; i < argc; ++i) {
        if (std::strcmp(argv[i], "--limit") == 0 && i + 1 < argc) {
            limit = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (std::strcmp(argv[i], "--dump-output") == 0 && i + 1 < argc) {
            // Debug: dump the raw softmax-free output0 [1,13,8400] of the first
            // image so the post-processing can be compared independently.
            dump_output = argv[++i];
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    std::vector<fs::path> files;
    for (const auto& entry : fs::directory_iterator(image_dir)) {
        if (entry.is_regular_file() && is_image(entry.path())) {
            files.push_back(entry.path());
        }
    }
    std::sort(files.begin(), files.end());
    if (limit >= 0 && static_cast<int>(files.size()) > limit) {
        files.resize(static_cast<size_t>(limit));
    }
    if (files.empty()) {
        std::cerr << "no images in " << image_dir << "\n";
        return 1;
    }

    YoloV8DetectorORT detector(model, 0.2f);

    std::ofstream file_out;
    std::ostream* out = &std::cout;
    if (!out_path.empty()) {
        file_out.open(out_path);
        if (!file_out) {
            std::cerr << "cannot open " << out_path << "\n";
            return 1;
        }
        out = &file_out;
    }

    int processed = 0;
    for (const auto& path : files) {
        cv::Mat bgr = cv::imread(path.string(), cv::IMREAD_COLOR);
        if (bgr.empty()) {
            std::cerr << "skip (unreadable): " << path << "\n";
            continue;
        }
        if (bgr.cols != 1280 || bgr.rows > 800) {
            std::cerr << "skip (size " << bgr.cols << "x" << bgr.rows << "): " << path << "\n";
            continue;
        }

        cv::Mat bgra;
        cv::cvtColor(bgr, bgra, cv::COLOR_BGR2BGRA);

        if (!dump_output.empty() && processed == 0) {
            detector.DebugDumpOutput(bgra, dump_output);
        }

        auto detections = detector.Inference(bgra);

        *out << "{\"file\":\"" << escape(path.filename().string()) << "\",\"detections\":[";
        for (size_t i = 0; i < detections.size(); ++i) {
            const auto& d = detections[i];
            if (i)
                *out << ",";
            *out << "{\"class_id\":" << d.class_id << ",\"confidence\":" << d.confidence
                 << ",\"x\":" << d.bbox.x << ",\"y\":" << d.bbox.y << ",\"w\":" << d.bbox.width
                 << ",\"h\":" << d.bbox.height << "}";
        }
        *out << "]}\n";
        processed++;
    }

    std::cerr << "processed " << processed << " images\n";
    return 0;
}
