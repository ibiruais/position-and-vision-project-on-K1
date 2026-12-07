#pragma once

/**
 * Simulation entry point.
 *
 * In simulation mode the firmware has no real game controller handshake and no
 * robot that is already walking: AlwaysPlayGC reports Play, and the virtual K1
 * starts in kPrepare.  SimMock waits until rt/low_state is flowing and then
 * asks booster-motion (running with -mode sim in the Studio container) to
 * switch to walking, which is what the competition agents expect.
 */
class SimMock {
public:
    void start();
};
