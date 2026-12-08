#pragma once

#include <cam_constants.h>
#include <cam_pose.h>
#include <channel.h>
#include <ellipse.h>
#include <imu.h>
#include <imu_joint_state.h>
#include <line.h>
#include <linecross.h>
#include <linegroup.h>
#include <logging.h>
#include <object_hypothesis.h>
#include <odometer.h>
#include <parameter_tuner.h>
#include <point_2d.h>
#include <position.h>
#include <robot_time.h>
#include <sensor_pub_sub.h>
#include <soccerfield.h>
#include <vision_pub_sub.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <optional>
#include <tuple>
#include <unordered_set>
#include <vector>

#include "cam_pose.h"
#include "gc_pub_sub.h"

struct LocAutoParams {
    float field_length = 14.0f;
    float field_width = 9.0f;
    float d_min_parallel = 1.0f;
    float field_margin_x = 1.3f;
    float field_margin_y = 1.3f;
    float min_line_length = 0.20f;
    float long_line_threshold = 2.50f;
    float max_dist = 0.20f;
    float max_dist_long_lines = 0.45f;
    float merge_radius = 0.50f;
    float init_streak_tol = 0.60f;
    float p2p_tol_base = 0.54f;
    float p2p_tol_slope = 0.08f;
    float max_assoc_dist = 10.0f;
    size_t max_lines_per_group = 8;
    size_t hard_too_many_lines = 16;
    float gate_medium = 4.0f;
    float gate_low = 2.0f;
    float dist_fac_near = 2.0f;
    float dist_fac_far = 8.0f;
    float match_radius = 0.72f;
    float match_yaw = 0.45f;
    float own_half_ref_x = 3.5f;
    float mirror_sep = 2.5f;
    float near_half_dist = 3.5f;
    float cross_slack = -0.84f;
    bool minimal_field = false;
    int64_t reloc_lost_us = 1'500'000;
};

class Localization {
public:
    // Describes the how a point-like feature (penalty spot, goal post, etc.) and a line interact.
    struct FeatureLine {
        float dist;  //!< (Extended) orthogonal distance to the feature
        float angle; /**< Angle of the line wrt the direction of the robot. Lines along the length
                        of the field are 0, lines across the field (e.g. center line) are M_PI/2.
                        (Or M_PI and -M_PI/2) */
        size_t id;   //!< Id of the line in field_lines
    };

    struct PointFeature {
        point_2d pos;
        size_t feature_id;
        std::vector<FeatureLine> lines;
    };

    struct ProjectedPointFeature {
        point_2d pos;
        htwk::ObjectType type;
    };

    static LocAutoParams computeAutoParams(const std::vector<htwk::Line>& model_lines) {
        const float L = std::max(1.5f, SoccerField::length());
        const float W = std::max(1.0f, SoccerField::width());
        const float S = std::min(L, W);
        const float D_diag = std::hypot(L, W);
        const float B = std::max(0.3f, SoccerField::getParameter().fieldBorder);

        // Compute minimum vertical separation between non-coincident parallel playable lines
        // (exclude goal net lines outside [-L/2, L/2] so small goalDepth never collapses scale).
        float d_min_parallel = S * 0.5f;
        std::vector<htwk::Line> playable_lines;
        playable_lines.reserve(model_lines.size());
        for (auto l : model_lines) {
            if (std::abs(l.p1().x) <= L * 0.5f + 1e-3f &&
                std::abs(l.p2().x) <= L * 0.5f + 1e-3f) {
                l.convertToHessian();
                playable_lines.push_back(l);
            }
        }
        for (size_t i = 0; i < playable_lines.size(); ++i) {
            for (size_t j = i + 1; j < playable_lines.size(); ++j) {
                const float ang = std::abs(playable_lines[i].angle_to(playable_lines[j]));
                if (ang < 5_deg || ang > 175_deg) {
                    const float sep = playable_lines[i].extendedDistance(playable_lines[j].p1());
                    if (sep > 0.15f) {
                        d_min_parallel = std::min(d_min_parallel, sep);
                    }
                }
            }
        }

        LocAutoParams p;
        p.field_length = L;
        p.field_width = W;
        p.d_min_parallel = d_min_parallel;
        p.field_margin_x = std::max(0.65f, B + 0.30f);
        p.field_margin_y = std::max(0.65f, B + 0.30f);

        p.min_line_length = std::clamp(S * 0.025f, 0.12f, 0.25f);
        p.long_line_threshold = std::clamp(S * 0.32f, 1.40f, 3.00f);
        p.max_dist = std::max(0.12f, std::min(0.45f * d_min_parallel,
                                              std::clamp(0.12f + 0.008f * S, 0.14f, 0.22f)));
        p.max_dist_long_lines =
                std::max(p.max_dist, std::min(0.45f * d_min_parallel,
                                              std::clamp(0.20f + 0.025f * S, 0.26f, 0.50f)));

        p.merge_radius = std::max(0.25f, std::min(0.45f * d_min_parallel,
                                                  std::clamp(0.25f + 0.03f * S, 0.28f, 0.60f)));
        p.init_streak_tol = std::clamp(p.merge_radius * 1.3f, 0.35f, 0.60f);
        p.p2p_tol_base = std::clamp(0.22f + 0.035f * S, 0.28f, 0.60f);
        p.p2p_tol_slope = 0.08f;
        p.max_assoc_dist = std::min(10.0f, D_diag * 0.85f);

        p.max_lines_per_group = 8;
        p.hard_too_many_lines = 16;

        p.gate_medium = std::clamp(D_diag * 0.25f, 1.50f, 4.50f);
        p.gate_low = std::clamp(D_diag * 0.14f, 0.90f, 2.50f);
        p.dist_fac_near = std::clamp(S * 0.22f, 1.00f, 2.50f);
        p.dist_fac_far = std::clamp(D_diag * 0.55f, 4.00f, 10.0f);
        p.match_radius = std::clamp(S * 0.08f, 0.45f, 0.75f);
        p.match_yaw = 0.45f;

        p.own_half_ref_x = L * 0.25f;
        p.mirror_sep = std::clamp(S * 0.30f, 1.20f, 2.50f);
        p.near_half_dist = std::clamp(L * 0.25f, 1.20f, 3.50f);
        p.cross_slack = -std::clamp(L * 0.06f, 0.25f, 1.00f);

        p.minimal_field = (playable_lines.size() < 11);
        p.reloc_lost_us = 1'500'000;
        return p;
    }

    Localization(PlayerIdx idx) : idx(idx), auto_params_(computeAutoParams(field_lines)) {
        // Initialize last_odo in constructor
        last_odo = std::make_shared<Odometer>();
        last_odo->x = 0;
        last_odo->y = 0;
        last_odo->theta = 0;

        // Precompute hessian for model lines to avoid multi-threading issues on concurrent access.
        for (auto& l : field_lines)
            l.convertToHessian();

        for (size_t i = 0; i < field_lines.size(); i++) {
            for (size_t j = i + 1; j < field_lines.size(); j++) {
                if (auto intersection = field_lines[i].intersect(field_lines[j])) {
                    if (std::any_of(line_intersections.begin(), line_intersections.end(),
                                    [&intersection](const auto& pt) {
                                        return intersection->dist(-pt) == 0;
                                    }))
                        continue;
                    line_pairs.emplace_back(i, j);
                    line_intersections.push_back(*intersection);
                }
            }
        }
        std::unordered_multimap<htwk::ObjectType, point_2d> point_objects;
        const auto penalty_spots = SoccerField::penaltySpots();
        if (!penalty_spots.empty() && SoccerField::hasPenaltySpot()) {
            point_objects.emplace(htwk::ObjectType::PENALTY_SPOT, penalty_spots[0]);
        }
        for (const auto& p : SoccerField::get_L()) {
            point_objects.emplace(htwk::ObjectType::L_SPOT, p);
        }
        for (const auto& p : SoccerField::get_T()) {
            point_objects.emplace(htwk::ObjectType::T_SPOT, p);
        }
        for (const auto& p : SoccerField::get_X()) {
            point_objects.emplace(htwk::ObjectType::X_SPOT, p);
        }

        // Center circle is feature 0
        size_t feature_id = 1;
        for (const auto& [type, pos] : point_objects) {
            PointFeature feature{.pos = pos, .feature_id = feature_id++};
            for (size_t i = 0; i < field_lines.size(); ++i) {
                if (field_lines[i].distance(pos) > auto_params_.max_assoc_dist)
                    continue;
                feature.lines.push_back({.dist = field_lines[i].extendedDistance(pos),
                                         .angle = field_lines[i].u().to_direction(),
                                         .id = i});
            }
            point_feature_model[type].emplace_back(feature);
        }

        LOG_F(INFO,
              "Localization auto-params (%.2fx%.2fm, d_min_par=%.2f, minimal=%d): "
              "max_dist=%.3f long_thresh=%.2f long_dist=%.3f merge=%.3f gate=%.2f/%.2f "
              "match_r=%.2f mirror_sep=%.2f near_half=%.2f lines=%zu inter=%zu",
              auto_params_.field_length, auto_params_.field_width, auto_params_.d_min_parallel,
              (int)auto_params_.minimal_field, auto_params_.max_dist,
              auto_params_.long_line_threshold, auto_params_.max_dist_long_lines,
              auto_params_.merge_radius, auto_params_.gate_medium, auto_params_.gate_low,
              auto_params_.match_radius, auto_params_.mirror_sep, auto_params_.near_half_dist,
              field_lines.size(), line_intersections.size());
    }

    void proceed(CamPose& cam_pose, int64_t timestamp_us);
    htwk::Position getPosition() {
        std::lock_guard<std::mutex> lock(mutex);
        return position;
    }
    float getQuality() {
        std::lock_guard<std::mutex> lock(mutex);
        return loc_quality;
    }
    const LocAutoParams& getAutoParams() const {
        return auto_params_;
    }
    std::optional<PitchRoll> angleFromEllipse(const htwk::Ellipse& e);
    bool isGoodProjection() {
        return good_projection;
    }

    std::vector<Hypothesis> hypothesesPointFeatures(
            const std::vector<ProjectedPointFeature>& projected_points,
            std::vector<htwk::Line>& projected);
    // Matching the longest line gives a 0.25 bonus in matched_lines.
    std::pair<std::vector<Hypothesis>, float /*matched_lines*/> hypothesesLines(
            const std::vector<htwk::Line>& projected);
    std::vector<Hypothesis> merge(const std::vector<Hypothesis>& hyps);

private:
    bool matchesLine(htwk::Line& model, const htwk::Line& perception) const;
    bool matchesAnyLine(std::vector<htwk::Line>& model, const htwk::Line& perception) const;
    int countLineMatches(std::vector<htwk::Line>& model,
                         const std::vector<htwk::Line>& perceptions) const;
    bool inOwnHalf(const Hypothesis& hyp) const;

    htwk::ChannelSubscriber<std::shared_ptr<Odometer>> odometer_subscriber =
            htwk::odometer_channel.create_subscriber();
    std::shared_ptr<Odometer> last_odo;  // Member declaration only
    htwk::ChannelSubscriber<GCState> gc_state_sub = gc_state.create_subscriber();

    htwk::ChannelSubscriber<std::vector<htwk::LineGroup>> lines_subscriber =
            lines_channel.create_subscriber();

    htwk::ChannelSubscriber<std::vector<htwk::ObjectHypothesis>> point_features_subscriber =
            point_features_channel.create_subscriber();

    std::vector<htwk::Line> projectLines(const std::vector<htwk::LineGroup>& line_groups,
                                         CamPose& cam_pose);
    void visualizeRelative(const std::vector<htwk::Line>& lines,
                           const std::vector<ProjectedPointFeature>& projected_points,
                           CamPose& cam_pose);
    std::vector<Hypothesis> hypothesesCircle(const htwk::Ellipse& ellipse,
                                             const std::vector<htwk::LineGroup>& line_groups,
                                             CamPose& cam_pose);
    std::optional<Hypothesis> pointFeatureTriangulation(const point_2d& p1, const point_2d& p2,
                                                        float d1, float d2);
    void evaluateSideSwitching(int64_t image_time);

    std::vector<htwk::Line> field_lines = SoccerField::getFieldLines();
    LocAutoParams auto_params_;
    std::vector<std::pair<size_t, size_t>> line_pairs;
    std::unordered_map<htwk::ObjectType, std::vector<PointFeature>> point_feature_model;
    std::vector<point_2d> line_intersections;
    std::atomic_bool initialized{false};  // guarded by mutex
    htwk::Position position;              // guarded by mutex
    float loc_quality = 0;                // guarded by mutex
    std::mutex mutex;
    // max correction
    static constexpr float f = 0.5f;
    static constexpr float f_yaw = 0.5f;
    // correction factors
    static constexpr float fp = 0.1f;
    static constexpr float fp_yaw = 0.15f;
    int64_t last_image_time = time_us();
    int64_t last_side_switch = 0;
    int64_t lost_start_us_ = 0;
    int lost_frames = 0;
    int reloc_streak = 0;
    int zero_feature_streak = 0;
    bool had_reset_blackout = false;
    htwk::Position reloc_candidate{};
    int init_streak = 0;
    htwk::Position init_candidate{};
    bool too_many_lines = false;
    bool good_projection = false;
    PlayerIdx idx;
};
