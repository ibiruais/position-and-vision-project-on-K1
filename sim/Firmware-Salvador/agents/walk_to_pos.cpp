#include "walk_to_pos.h"

#include <localization_utils.h>

#include "keepgoalorder.h"
#include "moveballgoalorder.h"
#include "walktopositionorder.h"

using namespace htwk;
using namespace std;

htwk::Position WalkToPositionAgent::handelHeadAngle(htwk::Position order_pos,
                                                    WalkToPositionOrder::Mode order_mode,
                                                    htwk::Position current_pos) {
    htwk::Position dest = order_pos;
    if (order_mode != WalkToPositionOrder::Mode::USE_A &&
        order_mode != WalkToPositionOrder::Mode::FOCUS_DIRECTION) {
        if (gc_state_sub.latest().state == GameState::Ready) {
            focus = HeadFocus::LOC;
            dest.a = current_pos.a;
        } else {
            focus = HeadFocus::BALL;
            std::optional<RelBall> rel_ball = rel_ball_sub.latest();
            std::optional<TeamComData> striker = striker_sub.latest();
            if (rel_ball) {
                dest.a = normalizeRotation(rel_ball->pos_rel.to_direction() + current_pos.a);
            } else if (striker && striker->ball) {
                dest.a = normalizeRotation(
                        LocalizationUtils::absToRel(
                                LocalizationUtils::relToAbs(striker->ball->pos_rel, striker->pos),
                                current_pos)
                                .to_direction() +
                        current_pos.a);
            } else {
                focus = HeadFocus::LOC;
                dest.a = current_pos.a;
            }
        }
    }
    return dest;
}

MotionCommand WalkToPositionAgent::proceed(std::shared_ptr<Order> order) {
    // TODO: Avoid obstacles from order
    if (!isOrder<WalkToPositionOrder, KeepGoalOrder, MoveBallGoalOrder>(order))
        return MotionCommand::Nothing;

    std::shared_ptr<htwk::NearObstacleTrackerResult> near_obstacle_tracker_result =
            near_obstacle_tracker_result_sub.latest();
    if (!near_obstacle_tracker_result) {
        LOG_F(ERROR, "No near obstacle tracker result available.");
        exit(43);
        return MotionCommand::Nothing;
    }

    htwk::Position dest;
    std::vector<vectorfield::Influencer> obstacles;
    std::vector<RobotDetection> rel_robots = rel_robots_sub.latest();
    std::optional<LocPosition> current_pos = pos_sub.latest();
    float omni_dist = 3.75f;
    if (!current_pos) {
        return MotionCommand::Nothing;
    }
    for (const auto& robot : rel_robots) {
        obstacles.push_back(vectorfield::Influencer{
                .position = LocalizationUtils::relToAbs(robot.pos_rel, current_pos->position),
                .radius = 1.5f,
                .deflection = 1.5f,
                .flee = false});
    }

    focus = HeadFocus::LOC;
    bool focus_a = false;

    if (isOrder<WalkToPositionOrder>(order)) {
        auto* wtp_order = dynamic_cast<WalkToPositionOrder*>(order.get());

        dest = handelHeadAngle(wtp_order->pos, wtp_order->mode, current_pos->position);
        obstacles.insert(obstacles.end(), wtp_order->obstacle_influencers.begin(),
                         wtp_order->obstacle_influencers.end());

        focus_a = wtp_order->mode == WalkToPositionOrder::Mode::FOCUS_DIRECTION;
        if (wtp_order->head_focus)
            focus = *wtp_order->head_focus;
    } else if (isOrder<MoveBallGoalOrder>(order)) {
        std::optional<RelBall> rel_ball = rel_ball_sub.latest();
        if (!rel_ball) {
            return MotionCommand::Nothing;
        }
#ifdef STUDIO_SIM_CAMERA
        // Pure robot-relative visual servoing toward the ball: immune to loc yaw/XY drift
        // and avoids the omni_dist=3m + dest.a=0 trap that turned away from the ball.
        const float ball_dist = rel_ball->pos_rel.norm();
        const float ball_angle = rel_ball->pos_rel.to_direction();
        const float angle_goodness = 1.f - clamp(std::abs(ball_angle) / 60_deg, 0.f, 1.f);
        return MotionCommand::Walk(
                {.dx = clamp(ball_dist * 0.6f, 0.f, 0.28f) * angle_goodness,
                 .dy = 0.f,
                 .da = clamp(ball_angle * 1.4f, -0.45f, 0.45f)},
                HeadFocus::BALL);
#else
        dest = {LocalizationUtils::relToAbs(rel_ball->pos_rel, current_pos->position), 0};
        focus = HeadFocus::BALL;
        omni_dist = 3.0f;  // Change also in dribble.cpp!!
#endif
    } else {
        auto* kg_order = dynamic_cast<KeepGoalOrder*>(order.get());
        dest = handelHeadAngle(kg_order->pos, WalkToPositionOrder::Mode::SUPPORTER,
                               current_pos->position);
    }

#ifdef STUDIO_SIM_CAMERA
    // Keep walk targets inside field lines so false detections or edge drifts don't push into walls.
    if (!isOrder<KeepGoalOrder>(order)) {
        const float max_fx = SoccerField::length() / 2.f - 0.15f;
        const float max_fy = SoccerField::width() / 2.f - 0.15f;
        dest.x = clamp(dest.x, -max_fx, max_fx);
        dest.y = clamp(dest.y, -max_fy, max_fy);
    }
    if (current_pos->quality > 0.25f) {
        const float bound_x = SoccerField::length() / 2.f + 0.15f;
        const float bound_y = SoccerField::width() / 2.f + 0.15f;
        if (std::abs(current_pos->position.x) > bound_x ||
            std::abs(current_pos->position.y) > bound_y) {
            point_2d safe_in(clamp(current_pos->position.x, -(SoccerField::length() / 2.f - 0.8f),
                                   SoccerField::length() / 2.f - 0.8f),
                             clamp(current_pos->position.y, -(SoccerField::width() / 2.f - 0.8f),
                                   SoccerField::width() / 2.f - 0.8f));
            point_2d to_in = safe_in - current_pos->position.point();
            float desired_a = to_in.to_direction();
            float err_a = normalizeRotation(desired_a - current_pos->position.a);
            float good = 1.f - clamp(std::abs(err_a) / 70_deg, 0.f, 1.f);
            return MotionCommand::Walk(
                    {.dx = 0.22f * good, .dy = 0.f, .da = clamp(err_a * 1.5f, -0.45f, 0.45f)},
                    HeadFocus::LOC);
        }
    }
#endif

    htwk::log_rerun("soccerfield/agents/walk_to_pos/dest",
                    rerun::LineStrips2D(
                            {{{{current_pos->position.point().x, current_pos->position.point().y},
                               {dest.point().x, dest.point().y}}}}));

    float accuracy = 0.3f;
    if (isOrder<KeepGoalOrder>(order))
        accuracy = 0.2f;
    if (isOrder<WalkToPositionOrder>(order) &&
        dynamic_cast<WalkToPositionOrder*>(order.get())->precise)
        accuracy = 0.1f;
    if ((dest - current_pos->position).weightedNorm(1.f) < accuracy) {
        return MotionCommand::Stand(focus);
    }

    point_2d dest_rel = LocalizationUtils::absToRel(dest.point(), current_pos->position);
    if (isOrder<WalkToPositionOrder>(order) &&
        dynamic_cast<WalkToPositionOrder*>(order.get())->mode ==
                WalkToPositionOrder::Mode::SUPPORTER &&
        gc_state_sub.latest().state == GameState::Playing && dest_rel.norm() >= 1.25f) {
        focus = HeadFocus::LOC;
    }

    // Ignore the whole "we-walk-around-stuff" if we are close to the target (1m) and didn't get an
    // explicit obstacle to avoid from the Order or if we're in FOCUS_DIRECTION mode.
    bool close_obstacle = false;
    for (const auto& obstacle : obstacles) {
        if (obstacle.position.dist(current_pos->position.point()) <= 1.7f) {
            close_obstacle = true;
            break;
        }
    }
    if (focus_a || dest_rel.norm() < omni_dist) {
        if (isOrder<KeepGoalOrder>(order) &&
            std::abs(normalizeRotation(dest.a - current_pos->position.a)) < 90_deg) {
            focus = HeadFocus::BALL_GOALIE;
        }
#ifdef STUDIO_SIM_CAMERA
        constexpr float max_vx = 0.28f;
        constexpr float max_vy = 0.25f;
        constexpr float max_va = 0.45f;
#else
        constexpr float max_vx = 1.0f;
        constexpr float max_vy = 0.75f;
        constexpr float max_va = 1.0f;
#endif
        return MotionCommand::Walk(
                {.dx = clamp(dest_rel.x * 1.f, -0.15f, max_vx),
                 .dy = clamp(dest_rel.y * 1.f, -max_vy, max_vy),
                 .da = clamp(normalizeRotation(dest.a - current_pos->position.a) * 2.f, -max_va,
                             max_va)},
                focus);
    }

    // Walk around lying robots that we can't see using the far obstacle tracker.
    if (near_obstacle_tracker_result->corridorBlocked(0.75f, 0.4f) &&
        std::abs(current_pos->position.x) < SoccerField::length() / 2.f + 0.4f &&
        std::abs(current_pos->position.y) < SoccerField::width() / 2.f + 0.4f) {
        // TODO: Choose more wisely than just going towards the line between the ball and the own
        // goal.
        avoidance_side_decision_reset_time = time_us() + 3_s;
        if (avoidance_side_decision == 0) {
            for (const point_2d& gp : SoccerField::getGoalPosts()) {
                if (gp.dist(current_pos->position.point()) < 1.f) {
                    avoidance_side_decision = -sgn(Line(gp, gp + point_2d(2 * gp.x, gp.y))
                                                           .side(current_pos->position.point()));
                }
            }
            if (avoidance_side_decision == 0) {
                avoidance_side_decision =
                        sgn(Line(dest.point(), SoccerField::ownGoal())
                                    .angle_to(Line(dest.point(), current_pos->position.point())));
            }
        }
        float speed = 1.0f * avoidance_side_decision;
        bool far_blocked = near_obstacle_tracker_result->corridorBlocked(0.6f, 0.4f);
        bool near_blocked = near_obstacle_tracker_result->corridorBlocked(0.375f, 0.5f);
        float obs_dx = near_blocked ? -0.13f : (far_blocked ? 0.f : 0.12f);
        float obs_dy = near_blocked ? (speed / 1.25f) : speed;
        float obs_da = -obs_dy / std::max(0.4f, dest_rel.magnitude()) + dest_rel.to_direction();
#ifdef STUDIO_SIM_CAMERA
        obs_dx = clamp(obs_dx, -0.18f, 0.25f);
        obs_dy = clamp(obs_dy, -0.25f, 0.25f);
        obs_da = clamp(obs_da, -0.45f, 0.45f);
#endif
        return MotionCommand::Walk({.dx = obs_dx, .dy = obs_dy, .da = obs_da}, focus);
    } else if (avoidance_side_decision != 0 && time_us() > avoidance_side_decision_reset_time) {
        avoidance_side_decision = 0;
    }

    // Compose the destination vector by passing the data through the vectorfield, add the target
    // vector (source->target) and transform the resulting vector from absolute to robot relative to
    // get the direction. Fun fact: if we forget the transformation to the relative frame, we start
    // to walk in circles ... because the direction vector does not change, duh!!!1!1
    point_2d dest_vec =
            vectorfield::calcDirection(current_pos->position, dest, obstacles).normalized();
    dest_vec += (dest.point() - current_pos->position.point()).normalized();
    float dest_angle = normalizeRotation(dest_vec.to_direction() - current_pos->position.a);
    float angle_goodness = 1.f - clamp(std::abs(dest_angle) / 90_deg, 0.f, 1.f);

#ifdef STUDIO_SIM_CAMERA
    constexpr float far_max_vx = 0.28f;
    constexpr float far_max_va = 0.45f;
#else
    constexpr float far_max_vx = 1.0f;
    constexpr float far_max_va = 1.5f;
#endif
    return MotionCommand::Walk(
            {.dx = far_max_vx * angle_goodness,
             .dy = 0.f,
             .da = clamp(dest_angle * 2.f * (1.f - 0.7f * angle_goodness), -far_max_va,
                         far_max_va)},
            focus);
}
