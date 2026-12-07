#include "studio_sim_camera.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

#include "image.h"
#include "logging.h"
#include "robot_time.h"

namespace {

// Intrinsics reported by /rgbd_camera/rgb/camera_info in Booster Studio
// (docs/00 section 21).  Overridable for experiments.
float env_float(const char* name, float fallback) {
    const char* v = getenv(name);
    if (!v || !*v)
        return fallback;
    return std::stof(v);
}

int64_t header_to_us(const hywk_sim::ShmHeader& h) {
    const int64_t sec = static_cast<int64_t>(h.timestamp_sec);
    const int64_t nsec = static_cast<int64_t>(h.timestamp_nanosec);
    if (sec == 0 && nsec == 0)
        return time_us();
    return sec * 1'000'000 + nsec / 1'000;
}

}  // namespace

StudioSimCamera::StudioSimCamera() = default;

StudioSimCamera::~StudioSimCamera() {
    stop();
}

void StudioSimCamera::open_shm() {
    fd_ = shm_open(hywk_sim::kRgbShmName, O_RDONLY, 0666);
    if (fd_ == -1) {
        throw std::runtime_error(std::string("shm_open(") + hywk_sim::kRgbShmName +
                                 ") failed: " + strerror(errno) +
                                 " - is sim_bridge/hywk_cam_shm_bridge.py running?");
    }

    struct stat st {};
    if (fstat(fd_, &st) == -1) {
        close(fd_);
        fd_ = -1;
        throw std::runtime_error(std::string("fstat failed: ") + strerror(errno));
    }
    size_ = static_cast<size_t>(st.st_size);

    ptr_ = mmap(nullptr, size_, PROT_READ, MAP_SHARED, fd_, 0);
    if (ptr_ == MAP_FAILED) {
        ptr_ = nullptr;
        close(fd_);
        fd_ = -1;
        throw std::runtime_error(std::string("mmap failed: ") + strerror(errno));
    }

    sem_ = sem_open(hywk_sim::kRgbSemName, 0);
    if (sem_ == SEM_FAILED) {
        munmap(ptr_, size_);
        ptr_ = nullptr;
        close(fd_);
        fd_ = -1;
        throw std::runtime_error(std::string("sem_open(") + hywk_sim::kRgbSemName +
                                 ") failed: " + strerror(errno));
    }

    LOG_F(INFO, "StudioSimCamera: attached to %s (%zu bytes)", hywk_sim::kRgbShmName, size_);
}

void StudioSimCamera::close_shm() {
    if (sem_ != SEM_FAILED) {
        sem_close(sem_);
        sem_ = SEM_FAILED;
    }
    if (ptr_) {
        munmap(ptr_, size_);
        ptr_ = nullptr;
    }
    if (fd_ != -1) {
        close(fd_);
        fd_ = -1;
    }
}

void StudioSimCamera::start() {
    open_shm();
    running_ = true;
    reader_ = std::thread([this]() { reader_thread(); });
}

void StudioSimCamera::stop() {
    running_ = false;
    if (sem_ != SEM_FAILED) {
        sem_post(sem_);  // wake the reader so it can observe running_ == false
    }
    if (reader_.joinable()) {
        reader_.join();
    }
    close_shm();
}

void StudioSimCamera::reader_thread() {
    while (running_) {
        // 200 ms timeout keeps stop() responsive even if the bridge dies.
        struct timespec ts {};
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_nsec += 200'000'000;
        if (ts.tv_nsec >= 1'000'000'000) {
            ts.tv_sec += 1;
            ts.tv_nsec -= 1'000'000'000;
        }
        int rc = sem_timedwait(sem_, &ts);
        if (!running_)
            break;
        if (rc == -1)
            continue;  // ETIMEDOUT: no new frame

        const auto* header = static_cast<const hywk_sim::ShmHeader*>(ptr_);
        if (header->encoding_len == 0 || header->width == 0 || header->height == 0) {
            continue;
        }
        const size_t header_bytes = offsetof(hywk_sim::ShmHeader, encoding) + header->encoding_len;
        const size_t expected = static_cast<size_t>(header->step) * header->height;
        const size_t depth_bytes =
                static_cast<size_t>(header->depth_step) * header->depth_height;
        if (header_bytes + expected + depth_bytes > size_) {
            LOG_F(WARNING, "StudioSimCamera: frame does not fit into shm (%zu + %zu > %zu)",
                  header_bytes, expected, size_);
            continue;
        }

        if (header->width != CAMERA_WIDTH || header->height != CAMERA_HEIGHT) {
            LOG_F(WARNING, "StudioSimCamera: got %ux%u, firmware expects %dx%d",
                  header->width, header->height, CAMERA_WIDTH, CAMERA_HEIGHT);
        }

        auto img = std::make_shared<Image>();
        img->frame_id = ++frame_counter_;
        img->timestamp_us = header_to_us(*header);
        img->timestamp_camera = img->timestamp_us;
        img->fx = env_float("HYWK_CAM_FX", 649.46f);
        img->fy = env_float("HYWK_CAM_FY", 649.46f);
        img->cx = env_float("HYWK_CAM_CX", 640.0f);
        img->cy = env_float("HYWK_CAM_CY", 360.0f);
        img->depth_width = static_cast<int>(header->depth_width);
        img->depth_height = static_cast<int>(header->depth_height);
        img->depth_data.assign(static_cast<size_t>(header->depth_width) * header->depth_height, 0);

        const uint8_t* src = reinterpret_cast<const uint8_t*>(ptr_) + header_bytes;

        // Depth is mono16 millimetres (renderer camera_info says 16UC1).  Fill
        // both the scaled and the metre buffers; HTWKVision's plane RANSAC and
        // the obstacle detector read data_depth_m.
        if (depth_bytes > 0 && header->depth_width == DEPTH_CAMERA_WIDTH &&
            header->depth_height == DEPTH_CAMERA_HEIGHT) {
            const uint8_t* depth_src = src + expected;
            for (uint32_t y = 0; y < header->depth_height; ++y) {
                const uint16_t* row = reinterpret_cast<const uint16_t*>(
                        depth_src + static_cast<size_t>(y) * header->depth_step);
                const size_t base = static_cast<size_t>(y) * DEPTH_CAMERA_WIDTH;
                for (uint32_t x = 0; x < header->depth_width; ++x) {
                    const uint16_t mm = row[x];
                    img->data_depth_scaled[base + x] = mm;
                    img->data_depth_m[base + x] = static_cast<float>(mm) * Image::DEPTH_SCALE;
                    img->depth_data[base + x] = mm;
                }
            }
        }

        const size_t copy_bytes =
                std::min<size_t>(img->data_bgra.size(),
                                 static_cast<size_t>(header->step) * header->height);
        if (header->step == static_cast<uint32_t>(CAMERA_WIDTH) * 4) {
            std::memcpy(img->data_bgra.data(), src, copy_bytes);
        } else {
            for (uint32_t y = 0; y < header->height; ++y) {
                std::memcpy(img->data_bgra.data() + static_cast<size_t>(y) * CAMERA_WIDTH * 4,
                            src + static_cast<size_t>(y) * header->step,
                            std::min<size_t>(static_cast<size_t>(CAMERA_WIDTH) * 4, header->step));
            }
        }

        {
            std::lock_guard<std::mutex> lock(mtx_);
            latest_ = std::move(img);
        }
        cv_.notify_one();
    }
}

std::shared_ptr<Image> StudioSimCamera::get_image() {
    std::unique_lock<std::mutex> lock(mtx_);
    if (!cv_.wait_for(lock, std::chrono::seconds(2),
                      [this]() { return latest_ != nullptr || !running_; })) {
        LOG_F(WARNING, "StudioSimCamera: no frame for 2 s");
        return nullptr;
    }
    auto img = std::move(latest_);
    latest_.reset();
    return img;
}
