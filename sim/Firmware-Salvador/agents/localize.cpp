#include "localize.h"

MotionCommand LocalizeAgent::proceed(std::shared_ptr<Order> /* order */) {
    std::optional<LocPosition> loc_position = loc_position_sub.latestIfExists();
    float locQual = loc_position ? loc_position->quality : 0.0f;

#ifdef STUDIO_SIM_CAMERA
    // Never hijack the robot to spin for field lines while the ball is already visible.
    if (rel_ball_sub.latest()) {
        lastLocTime = time_us();
        return MotionCommand::Nothing;
    }
    const float eff_min_qual = 0.08f;
    const float eff_min_qual_hyst = 0.25f;
    const float loc_turn_da = 0.35f;
#else
    const float eff_min_qual = minQual;
    const float eff_min_qual_hyst = minQualHysteresis;
    const float loc_walk_dx = 0.35f;
    const float loc_turn_da = 1.f;
#endif

    if (locQual < eff_min_qual || bestQual < eff_min_qual_hyst) {
        int64_t lastLocAge = time_us() - lastLocTime;
        int64_t lastLocTimeCycle = lastLocAge % (standTime + turnTime);
        int cycle_number = lastLocAge / (standTime + turnTime);

        // Just try to find the position by looking around.
        MotionCommand mc = MotionCommand::Stand(HeadFocus::LOC);

#ifndef STUDIO_SIM_CAMERA
        if (cycle_number != 0 && cycle_number % 4 == 0 && lastLocTimeCycle < 3_s) {
            mc = MotionCommand::Walk({.dx = loc_walk_dx, .dy = 0, .da = 0}, HeadFocus::LOC);
        }
#endif

        // If we stood there and haven't seen anything rotate slowly around ourself.
        if (lastLocTimeCycle > standTime) {
            mc = MotionCommand::Walk({.dx = 0, .dy = 0, .da = loc_turn_da}, HeadFocus::LOC);
        }

        bestQual = locQual;
        return mc;
    }

    lastLocTime = time_us();
    return MotionCommand::Nothing;
}
