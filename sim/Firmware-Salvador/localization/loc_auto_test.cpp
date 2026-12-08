#include <cam_constants.h>
#include <cam_pose.h>
#include <field_config_loader.h>
#include <gc_pub_sub.h>
#include <localization.h>
#include <localization_utils.h>
#include <loguru.hpp>
#include <robot_time.h>
#include <sensor_pub_sub.h>
#include <soccerfield.h>
#include <soccerfielddefinitions.h>
#include <vision_pub_sub.h>

#include <cassert>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

std::optional<point_2d> projectFieldPointToImage(const point_2d& field_pt, const htwk::Position& robot_pose,
                                                 const CamPose& cam_pose) {
    point_2d rel = LocalizationUtils::absToRel(field_pt, robot_pose);
    point_3d cam_pt = CamUtils::relToCam(rel, cam_pose);
    if (cam_pt.x <= 0.3f || cam_pt.x > 14.0f) {
        return std::nullopt;
    }
    point_2d px{-cam_pt.y * (cam_pose.get_fx() / cam_pt.x) + cam_pose.get_cx(),
                -cam_pt.z * (cam_pose.get_fy() / cam_pt.x) + cam_pose.get_cy()};
    if (px.x < 5.f || px.x >= CAMERA_WIDTH - 5.f || px.y < 5.f || px.y >= CAMERA_HEIGHT - 5.f) {
        return std::nullopt;
    }
    return px;
}

void feedSyntheticFrame(Localization& loc, const htwk::Position& gt_pose, float head_yaw,
                        float head_pitch, int64_t ts_us) {
    CamPose cam_pose(k1_leg_height, YPR(0.f, 0.f, 0.f), YawPitch(head_yaw, head_pitch),
                     CAMERA_HEIGHT, 649.46f, 649.46f, 640.f, 360.f);
    cam_pose.plane = CamUtils::kinematicGroundPlane(cam_pose);
    cam_pose.rotation = CamUtils::planeToHorizontalRotation(cam_pose.plane);

    std::vector<htwk::LineGroup> line_groups;
    for (const auto& fl : SoccerField::getFieldLines()) {
        // Skip goal net lines outside field
        if (std::abs(fl.p1().x) > SoccerField::length() * 0.5f + 1e-3f ||
            std::abs(fl.p2().x) > SoccerField::length() * 0.5f + 1e-3f) {
            continue;
        }
        // Sample sub-segments so long sidelines visible in frustum project cleanly
        constexpr int N = 16;
        std::vector<point_2d> vis_pts;
        for (int i = 0; i <= N; ++i) {
            float t = static_cast<float>(i) / N;
            point_2d w = fl.p1() * (1.f - t) + fl.p2() * t;
            if (auto px = projectFieldPointToImage(w, gt_pose, cam_pose)) {
                vis_pts.push_back(*px);
            }
        }
        if (vis_pts.size() >= 2) {
            htwk::Line edge(vis_pts.front(), vis_pts.back());
            if (edge.norm() >= 20.f) {
                htwk::LineGroup lg;
                for (int k = 0; k < 2; ++k) {
                    lg.lines[k].px1 = edge.p1().x;
                    lg.lines[k].py1 = edge.p1().y;
                    lg.lines[k].px2 = edge.p2().x;
                    lg.lines[k].py2 = edge.p2().y;
                    lg.lines[k].valid = true;
                }
                line_groups.push_back(lg);
            }
        }
    }

    std::vector<htwk::ObjectHypothesis> point_feats;
    auto push_pts = [&](const std::vector<point_2d>& pts, htwk::ObjectType type) {
        for (const auto& pt : pts) {
            for (int s : {1, -1}) {
                // Mirror half-field model points (avoid duplicating x==0 && y==0)
                if (s == -1 && std::abs(pt.x) < 1e-4f && std::abs(pt.y) < 1e-4f)
                    continue;
                point_2d full_pt = (s == 1) ? pt : point_2d{-pt.x, -pt.y};
                if (auto px = projectFieldPointToImage(full_pt, gt_pose, cam_pose)) {
                    htwk::ObjectHypothesis oh(*px, 10.f, 0.9f);
                    oh.prob = 0.9f;
                    oh.type = type;
                    point_feats.push_back(oh);
                }
            }
        }
    };
    push_pts(SoccerField::get_L(), htwk::ObjectType::L_SPOT);
    push_pts(SoccerField::get_T(), htwk::ObjectType::T_SPOT);
    push_pts(SoccerField::get_X(), htwk::ObjectType::X_SPOT);
    if (SoccerField::hasPenaltySpot()) {
        for (const auto& pt : SoccerField::penaltySpots()) {
            if (pt.norm() < 0.1f)
                continue;
            if (auto px = projectFieldPointToImage(pt, gt_pose, cam_pose)) {
                htwk::ObjectHypothesis oh(*px, 10.f, 0.9f);
                oh.prob = 0.9f;
                oh.type = htwk::ObjectType::PENALTY_SPOT;
                point_feats.push_back(oh);
            }
        }
    }

    lines_channel.publish(line_groups);
    point_features_channel.publish(point_feats);
    htwk::odometer_history.put(ts_us, Odometer{0.f, 0.f, 0.f});
    loc.proceed(cam_pose, ts_us);
}

void runLocalizationScenario(const std::string& name, const std::string& json_content,
                             const htwk::Position& gt_pose, int expected_own_half) {
    const std::string tmp_path = "/tmp/loc_test_" + name + ".json";
    {
        std::ofstream ofs(tmp_path);
        ofs << json_content;
    }
    FieldRuntimeConfig cfg = loadFieldConfig(tmp_path, std::nullopt, "adult_size");
    assert(cfg.loaded_from_file);
    assert(cfg.own_half == expected_own_half);

    SoccerField::set_instance(SoccerFieldInstance(cfg.field_params, 0));
    SoccerField::setOwnHalfSign(cfg.own_half);

    GCState gc_play{};
    gc_play.state = GameState::Playing;
    gc_play.my_team.players.resize(4, Player{false});
    gc_state.publish(gc_play);

    Localization loc(0);
    const LocAutoParams& ap = loc.getAutoParams();
    std::printf("[%s] L=%.2f W=%.2f d_min_par=%.2f max_dist_long=%.3f merge=%.3f minimal=%d\n",
                name.c_str(), ap.field_length, ap.field_width, ap.d_min_parallel,
                ap.max_dist_long_lines, ap.merge_radius, (int)ap.minimal_field);

    assert(ap.d_min_parallel > 0.45f);
    assert(ap.max_dist_long_lines <= 0.45f * ap.d_min_parallel + 1e-4f);

    int64_t ts = time_us();
    for (int f = 0; f < 6; ++f) {
        ts += 200'000;
        feedSyntheticFrame(loc, gt_pose, 0.f, 0.35f, ts);
    }

    const htwk::Position est = loc.getPosition();
    const float qual = loc.getQuality();
    const float pos_err = (est.point() - gt_pose.point()).norm();
    const float yaw_err = std::abs(normalizeRotation(est.a - gt_pose.a));
    std::printf("[%s] gt=(%.2f,%.2f,%.2f) est=(%.2f,%.2f,%.2f) pos_err=%.3fm yaw_err=%.3frad qual=%.2f\n",
                name.c_str(), gt_pose.x, gt_pose.y, gt_pose.a, est.x, est.y, est.a, pos_err,
                yaw_err, qual);
    assert(qual > 0.6f);
    assert(pos_err < 0.15f);
    assert(yaw_err < 0.08f);
    std::remove(tmp_path.c_str());
}

}  // namespace

int main(int argc, char** argv) {
    loguru::g_stderr_verbosity = loguru::Verbosity_INFO;
    setenv("HYWK_RERUN_ONLINE", "0", 1);
    setenv("HYWK_LOG_DIR", "/tmp/hywk_loc_test_logs", 1);

    // 1. Minimal 4x3m lab pitch (no penalty area, no goal box, no penalty spot)
    runLocalizationScenario("minimal_4x3",
                            R"({
                              "preset": "custom",
                              "own_half": -1,
                              "auto_scale_missing": false,
                              "dimensions": {
                                "field_length": 4.0,
                                "field_width": 3.0,
                                "field_border": 0.6,
                                "circle_diameter": 1.0,
                                "has_penalty_area": false,
                                "has_goal_box": false,
                                "has_penalty_spot": false
                              }
                            })",
                            htwk::Position{-1.3f, 0.2f, -0.1f}, -1);

    // 2. Compact 6x4m pitch with penalty area (no goal box), placed in +x half
    runLocalizationScenario("compact_6x4_plus_x",
                            R"({
                              "preset": "custom",
                              "own_half": 1,
                              "auto_scale_missing": true,
                              "dimensions": {
                                "field_length": 6.0,
                                "field_width": 4.0,
                                "field_border": 0.7,
                                "circle_diameter": 1.2,
                                "penalty_area_width": 1.3,
                                "penalty_area_height": 2.8,
                                "has_goal_box": false
                              }
                            })",
                            htwk::Position{2.1f, -0.3f, 3.05f}, 1);

    // 3. IFA 7.5x5m preset (goalDepth = 0.10m must NOT shrink d_min_parallel!)
    runLocalizationScenario("ifa_75x5",
                            R"({
                              "preset": "ifa",
                              "own_half": -1
                            })",
                            htwk::Position{-2.5f, 0.4f, 0.05f}, -1);

    // 4. Standard 14x9m AdultSize preset
    runLocalizationScenario("adult_14x9",
                            R"({
                              "preset": "adult_size",
                              "own_half": -1
                            })",
                            htwk::Position{-4.8f, 0.6f, -0.15f}, -1);

    // 5. Verify camera_calibration and odometer_calibration parsing
    {
        const std::string p = "/tmp/loc_test_cal.json";
        std::ofstream(p) << R"({
          "preset": "kid_size",
          "own_half": 1,
          "camera_calibration": {
            "override_enabled": true,
            "k1_leg_height": 0.451,
            "upper_cam_pitch": 0.123,
            "cam_neck": [0.055, -0.032, 0.095],
            "head_yaw_offset": 0.015,
            "head_pitch_offset": -0.02
          },
          "odometer_calibration": {
            "use_sdk_odom": false,
            "odom_scale_x": 1.08,
            "odom_scale_y": 0.94,
            "sdk_jump_gate_m": 0.25
          }
        })";
        FieldRuntimeConfig cfg = loadFieldConfig(p, std::nullopt, "adult_size");
        assert(cfg.field_params.fieldLength == 9.0f);
        assert(cfg.field_params.fieldWidth == 6.0f);
        assert(cfg.own_half == 1);
        assert(cfg.cam_cal.override_enabled);
        assert(std::abs(*cfg.cam_cal.k1_leg_height - 0.451f) < 1e-5f);
        assert(std::abs(*cfg.cam_cal.upper_cam_pitch - 0.123f) < 1e-5f);
        assert(std::abs(cfg.cam_cal.cam_neck->y - (-0.032f)) < 1e-5f);
        assert(std::abs(cfg.cam_cal.head_yaw_offset - 0.015f) < 1e-5f);
        assert(std::abs(cfg.odom_cal.odom_scale_x - 1.08f) < 1e-5f);
        assert(!cfg.odom_cal.use_sdk_odom);
        std::remove(p.c_str());
    }

    std::cout << "ALL loc_auto_test PASSED!" << std::endl;
    return 0;
}
