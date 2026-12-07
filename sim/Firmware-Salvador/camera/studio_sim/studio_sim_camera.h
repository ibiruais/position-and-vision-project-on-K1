#pragma once

#include <semaphore.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>

#include "../camera_connector.h"

namespace hywk_sim {

// POSIX shared-memory objects written by sim/sim_bridge/hywk_cam_shm_bridge.py
// and read by StudioSimCamera.
constexpr const char* kRgbShmName = "/HYWK_Sim_rgb_shm";
constexpr const char* kRgbSemName = "/HYWK_Sim_rgb_sem";

// Layout written by sim/sim_bridge/hywk_cam_shm_bridge.py.  Colour and depth
// are delivered in one shared-memory frame:
//
//   48-byte header | encoding ("bgra\0") | BGRA (step*height) | depth (uint16)
//
// The header is kept at 48 bytes (8*2 + 4*8) so the Python struct format is
// "<QQIIIIIIII" with no implicit padding.
struct ShmHeader {
    uint64_t timestamp_sec;
    uint64_t timestamp_nanosec;
    uint32_t width;
    uint32_t height;
    uint32_t step;
    uint32_t encoding_len;
    uint32_t depth_width;
    uint32_t depth_height;
    uint32_t depth_step;
    uint32_t reserved;
    char encoding[];
};

}  // namespace hywk_sim

/**
 * Camera connector for the Booster Studio simulation.
 *
 * The host-side booster-camera-renderer publishes JPEG frames on the ROS 2
 * topic /rgbd_camera/rgb/image_compressed inside the Studio container.  The
 * Python bridge (sim/sim_bridge/hywk_cam_shm_bridge.py) decodes those frames
 * and copies raw BGRA into POSIX shared memory.  This connector reads that
 * buffer and hands full Image objects to htwk::Camera, which computes the
 * camera pose from the IMU/head joint states and converts to YUV.
 */
class StudioSimCamera : public htwk::CameraConnector {
public:
    StudioSimCamera();
    ~StudioSimCamera() override;

    void start() override;
    void stop() override;

private:
    std::shared_ptr<Image> get_image() override;

    void open_shm();
    void close_shm();
    void reader_thread();

    void* ptr_ = nullptr;
    size_t size_ = 0;
    int fd_ = -1;
    sem_t* sem_ = SEM_FAILED;

    std::thread reader_;
    std::atomic<bool> running_{false};

    std::mutex mtx_;
    std::condition_variable cv_;
    std::shared_ptr<Image> latest_;
    uint64_t frame_counter_ = 0;
};
