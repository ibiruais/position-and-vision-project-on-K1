#include "sim_mock.h"

#include <booster/idl/b1/LowState.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/b1/b1_loco_client.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>

#include <atomic>
#include <chrono>
#include <thread>

#include "logging.h"

namespace {

std::atomic<int> g_low_state_msgs{0};

void low_state_counter(const void* /*msg*/) {
    g_low_state_msgs.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace

void SimMock::start() {
    LOG_F(INFO, "SimMock: waiting for rt/low_state from booster-physics");

    booster::robot::ChannelSubscriber<booster_interface::msg::LowState> low_state_sub(
            booster::robot::b1::kTopicLowState, &low_state_counter);
    low_state_sub.InitChannel();

    // booster-physics needs a moment after the container starts.  20 s is
    // generous; the renderer/physics typically come up in ~5 s.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (std::chrono::steady_clock::now() < deadline) {
        if (g_low_state_msgs.load(std::memory_order_relaxed) > 0)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (g_low_state_msgs.load(std::memory_order_relaxed) == 0) {
        LOG_F(ERROR, "SimMock: no rt/low_state after 20 s - is booster-physics running?");
        low_state_sub.CloseChannel();
        return;
    }

    LOG_F(INFO, "SimMock: rt/low_state alive (%d msgs), switching to walking mode",
          g_low_state_msgs.load(std::memory_order_relaxed));

    booster::robot::b1::B1LocoClient client;
    client.Init();
    if (!client.WaitForService(5000)) {
        LOG_F(ERROR, "SimMock: locomotion RPC service not available");
        low_state_sub.CloseChannel();
        return;
    }

    const int32_t ret = client.ChangeMode(booster::robot::RobotMode::kWalking);
    if (ret != 0) {
        LOG_F(ERROR, "SimMock: ChangeMode(kWalking) failed with status %d", ret);
    } else {
        LOG_F(INFO, "SimMock: ChangeMode(kWalking) succeeded");
    }

    low_state_sub.CloseChannel();
}
