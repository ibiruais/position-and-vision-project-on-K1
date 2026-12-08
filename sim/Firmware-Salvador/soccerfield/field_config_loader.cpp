#include "field_config_loader.h"

#include <soccerfielddefinitions.h>

#include <algorithm>
#include <boost/filesystem.hpp>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <cctype>
#include <cstdlib>
#include <loguru.hpp>

namespace {

using boost::property_tree::ptree;

std::string toLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::optional<SoccerFieldInstance::Parameter> presetByName(const std::string& name) {
    const std::string key = toLower(name);
    if (key == "adult_size" || key == "adultsize")
        return getSoccerFieldAdultSize();
    if (key == "kid_size" || key == "kidsize")
        return getSoccerFieldKidSize();
    if (key == "lab")
        return getSoccerFieldLab();
    if (key == "lab_75x5" || key == "lab75x5")
        return getSoccerFieldLab75x5();
    if (key == "nao_spl" || key == "naospl")
        return getSoccerFieldNaoSpl();
    if (key == "ifa")
        return getSoccerFieldIFA();
    if (key == "abu_dhabi" || key == "abudhabi")
        return getSoccerFieldAbuDhabi();
    if (key == "middsize" || key == "midsize")
        return getSoccerFieldMiddsize();
    if (key == "panda_eye" || key == "pandaeye")
        return getSoccerFieldPandaEye();
    return std::nullopt;
}

SoccerFieldInstance::Parameter autoScaleCustomField(float length, float width, const ptree& dims,
                                                      bool auto_scale) {
    SoccerFieldInstance::Parameter p{};
    p.fieldLength = length;
    p.fieldWidth = width;
    p.fieldBorder = dims.get<float>("field_border", 0.7f);
    p.lineWidth = dims.get<float>("line_width", length >= 18.0f ? 0.12f : 0.05f);

    if (auto_scale) {
        const float short_side = std::min(length, width);
        p.circleDiameter = std::clamp(short_side * 0.28f, 1.0f, 4.0f);
        p.goalPostDistance = std::clamp(width * 0.36f, 1.4f, 3.0f);
        p.goalDepth = 0.5f;
        p.hasPenaltyArea = true;
        p.penaltyAreaWidth = std::clamp(length * 0.22f, 0.8f, 5.0f);
        p.penaltyAreaHeight = std::clamp(width * 0.67f, 2.0f, 8.0f);
        // On small lab pitches (< 7 m), omit inner goal box by default unless requested
        // to avoid ultra-tight parallel lines causing false matches.
        p.hasGoalBox = (length >= 7.0f);
        p.goalBoxWidth = p.hasGoalBox ? p.penaltyAreaWidth * 0.5f : 0.0f;
        p.goalBoxHeight = p.hasGoalBox ? p.penaltyAreaHeight * 0.6f : 0.0f;
        p.hasPenaltySpot = true;
        p.penaltySpot2Goal = std::clamp(length * 0.15f, 0.8f, 3.5f);
        p.hasCornerCircles = false;
        p.cornerCircleRadius = 0.0f;
    } else {
        p.circleDiameter = 0.0f;
        p.goalPostDistance = std::min(2.0f, width * 0.5f);
        p.goalDepth = 0.0f;
        p.hasPenaltyArea = false;
        p.hasGoalBox = false;
        p.hasPenaltySpot = false;
        p.hasCornerCircles = false;
    }
    return p;
}

void applyDimensionOverrides(SoccerFieldInstance::Parameter& p, const ptree& dims) {
    auto opt_float = [&](const char* k, float& dst) {
        if (auto v = dims.get_optional<float>(k)) {
            dst = *v;
        }
    };
    auto opt_bool = [&](const char* k, bool& dst) {
        if (auto v = dims.get_optional<bool>(k)) {
            dst = *v;
        }
    };

    opt_float("field_length", p.fieldLength);
    opt_float("field_width", p.fieldWidth);
    opt_float("field_border", p.fieldBorder);
    opt_float("line_width", p.lineWidth);
    opt_float("circle_diameter", p.circleDiameter);
    opt_float("goal_post_distance", p.goalPostDistance);
    opt_float("goal_depth", p.goalDepth);

    opt_bool("has_penalty_area", p.hasPenaltyArea);
    opt_float("penalty_area_width", p.penaltyAreaWidth);
    opt_float("penalty_area_height", p.penaltyAreaHeight);

    opt_bool("has_penalty_spot", p.hasPenaltySpot);
    opt_float("penalty_spot_to_goal", p.penaltySpot2Goal);

    opt_bool("has_goal_box", p.hasGoalBox);
    opt_float("goal_box_width", p.goalBoxWidth);
    opt_float("goal_box_height", p.goalBoxHeight);

    opt_bool("has_corner_circles", p.hasCornerCircles);
    opt_float("corner_circle_radius", p.cornerCircleRadius);

    // If dimensions explicitly zero out optional features, keep flags consistent.
    if (dims.get_optional<float>("penalty_area_width") && p.penaltyAreaWidth <= 0.0f) {
        p.hasPenaltyArea = false;
    }
    if (dims.get_optional<float>("goal_box_width") && p.goalBoxWidth <= 0.0f) {
        p.hasGoalBox = false;
    }
    if (dims.get_optional<float>("penalty_spot_to_goal") && p.penaltySpot2Goal <= 0.0f) {
        p.hasPenaltySpot = false;
    }
}

void validateAndSanitize(SoccerFieldInstance::Parameter& p) {
    if (p.fieldLength < 1.5f) {
        LOG_F(WARNING, "field_length %.2f < 1.5m, clamping to 1.5m", p.fieldLength);
        p.fieldLength = 1.5f;
    }
    if (p.fieldWidth < 1.0f) {
        LOG_F(WARNING, "field_width %.2f < 1.0m, clamping to 1.0m", p.fieldWidth);
        p.fieldWidth = 1.0f;
    }
    p.fieldBorder = std::max(0.1f, p.fieldBorder);
    p.lineWidth = std::clamp(p.lineWidth, 0.02f, 0.30f);

    if (p.circleDiameter > p.fieldWidth - 0.1f) {
        LOG_F(WARNING, "circle_diameter %.2f >= field_width %.2f, clamping", p.circleDiameter,
              p.fieldWidth);
        p.circleDiameter = std::max(0.0f, p.fieldWidth - 0.2f);
    }
    if (p.goalPostDistance > p.fieldWidth - 0.1f) {
        p.goalPostDistance = std::max(0.5f, p.fieldWidth - 0.2f);
    }

    if (p.hasPenaltyArea) {
        if (p.penaltyAreaWidth <= 0.05f || p.penaltyAreaHeight <= 0.05f) {
            p.hasPenaltyArea = false;
        } else {
            const float max_pa_w = p.fieldLength * 0.45f;
            const float max_pa_h = p.fieldWidth - 0.1f;
            if (p.penaltyAreaWidth >= max_pa_w) {
                LOG_F(WARNING, "penalty_area_width %.2f too large for length %.2f, clamping",
                      p.penaltyAreaWidth, p.fieldLength);
                p.penaltyAreaWidth = max_pa_w;
            }
            if (p.penaltyAreaHeight >= max_pa_h) {
                LOG_F(WARNING, "penalty_area_height %.2f too large for width %.2f, clamping",
                      p.penaltyAreaHeight, p.fieldWidth);
                p.penaltyAreaHeight = max_pa_h;
            }
        }
    }

    if (!p.hasPenaltyArea) {
        if (p.hasGoalBox) {
            LOG_F(WARNING, "has_goal_box disabled because has_penalty_area is false");
        }
        p.hasGoalBox = false;
    } else if (p.hasGoalBox) {
        if (p.goalBoxWidth <= 0.05f || p.goalBoxHeight <= 0.05f) {
            p.hasGoalBox = false;
        } else {
            p.goalBoxWidth = std::min(p.goalBoxWidth, std::max(0.1f, p.penaltyAreaWidth - 0.1f));
            p.goalBoxHeight = std::min(p.goalBoxHeight, std::max(0.1f, p.penaltyAreaHeight - 0.1f));
        }
    }

    if (p.hasPenaltySpot) {
        if (p.penaltySpot2Goal <= 0.05f) {
            p.hasPenaltySpot = false;
        } else {
            p.penaltySpot2Goal = std::min(p.penaltySpot2Goal, p.fieldLength * 0.45f);
        }
    }

    if (!p.hasCornerCircles || p.cornerCircleRadius <= 0.01f) {
        p.hasCornerCircles = false;
        p.cornerCircleRadius = 0.0f;
    }
}

void parseCamCalibration(const ptree& root, CamCalibrationConfig& cam_cal) {
    auto node_opt = root.get_child_optional("camera_calibration");
    if (!node_opt)
        return;
    const ptree& node = *node_opt;
    cam_cal.override_enabled = node.get<bool>("override_enabled", true);
    if (!cam_cal.override_enabled)
        return;

    if (auto v = node.get_optional<float>("k1_leg_height")) {
        cam_cal.k1_leg_height = *v;
    }
    if (auto v = node.get_optional<float>("upper_cam_pitch")) {
        cam_cal.upper_cam_pitch = *v;
    }
    if (auto v = node.get_optional<float>("head_yaw_offset")) {
        cam_cal.head_yaw_offset = *v;
    }
    if (auto v = node.get_optional<float>("head_pitch_offset")) {
        cam_cal.head_pitch_offset = *v;
    }
    if (auto neck_opt = node.get_child_optional("cam_neck")) {
        std::vector<float> vals;
        for (const auto& item : *neck_opt) {
            vals.push_back(item.second.get_value<float>());
        }
        if (vals.size() == 3) {
            cam_cal.cam_neck = point_3d{vals[0], vals[1], vals[2]};
        } else {
            LOG_F(WARNING, "camera_calibration.cam_neck expected 3 elements, got %zu", vals.size());
        }
    }
}

void parseOdomCalibration(const ptree& root, OdomCalibrationConfig& odom_cal) {
    auto node_opt = root.get_child_optional("odometer_calibration");
    if (!node_opt)
        return;
    const ptree& node = *node_opt;
    odom_cal.use_sdk_odom = node.get<bool>("use_sdk_odom", odom_cal.use_sdk_odom);
    odom_cal.odom_scale_x = node.get<float>("odom_scale_x", odom_cal.odom_scale_x);
    odom_cal.odom_scale_y = node.get<float>("odom_scale_y", odom_cal.odom_scale_y);
    odom_cal.sdk_jump_gate_m = node.get<float>("sdk_jump_gate_m", odom_cal.sdk_jump_gate_m);
}

}  // namespace

std::string resolveFieldConfigPath(const std::string& cli_path) {
    if (!cli_path.empty()) {
        return cli_path;
    }
    if (const char* env_path = std::getenv("HYWK_FIELD_CONFIG"); env_path && *env_path) {
        return std::string(env_path);
    }
    const std::string robot_default = "/home/booster/etc/field_config.json";
    if (boost::filesystem::exists(robot_default)) {
        return robot_default;
    }
    const std::string local_default = "deploy/field_config.json";
    if (boost::filesystem::exists(local_default)) {
        return local_default;
    }
    return "";
}

FieldRuntimeConfig loadFieldConfig(const std::string& cli_path,
                                   std::optional<int> cli_own_half,
                                   const std::string& default_preset) {
    FieldRuntimeConfig cfg;
    cfg.preset_name = default_preset;
    cfg.field_params = presetByName(default_preset).value_or(getSoccerFieldAdultSize());

    const std::string resolved_path = resolveFieldConfigPath(cli_path);
    if (!resolved_path.empty()) {
        cfg.config_path = resolved_path;
        if (boost::filesystem::exists(resolved_path)) {
            try {
                ptree root;
                boost::property_tree::read_json(resolved_path, root);

                cfg.preset_name = root.get<std::string>("preset", default_preset);
                const bool auto_scale = root.get<bool>("auto_scale_missing", true);
                const auto dims_opt = root.get_child_optional("dimensions");

                if (auto preset_params = presetByName(cfg.preset_name)) {
                    cfg.field_params = *preset_params;
                    if (dims_opt) {
                        applyDimensionOverrides(cfg.field_params, *dims_opt);
                    }
                } else if (toLower(cfg.preset_name) == "custom") {
                    if (!dims_opt || !dims_opt->get_optional<float>("field_length") ||
                        !dims_opt->get_optional<float>("field_width")) {
                        LOG_F(ERROR,
                              "FieldConfig '%s': preset=custom requires dimensions.field_length "
                              "and dimensions.field_width; falling back to %s",
                              resolved_path.c_str(), default_preset.c_str());
                    } else {
                        const float l = dims_opt->get<float>("field_length");
                        const float w = dims_opt->get<float>("field_width");
                        cfg.field_params = autoScaleCustomField(l, w, *dims_opt, auto_scale);
                        applyDimensionOverrides(cfg.field_params, *dims_opt);
                    }
                } else {
                    LOG_F(ERROR, "FieldConfig '%s': unknown preset '%s', falling back to %s",
                          resolved_path.c_str(), cfg.preset_name.c_str(), default_preset.c_str());
                }

                if (auto own_half_opt = root.get_optional<int>("own_half")) {
                    cfg.own_half = (*own_half_opt > 0) ? 1 : -1;
                }
                parseCamCalibration(root, cfg.cam_cal);
                parseOdomCalibration(root, cfg.odom_cal);
                cfg.loaded_from_file = true;
            } catch (const std::exception& ex) {
                LOG_F(ERROR, "Failed to parse field config '%s': %s; falling back to %s",
                      resolved_path.c_str(), ex.what(), default_preset.c_str());
            }
        } else {
            LOG_F(ERROR, "Field config file '%s' does not exist; falling back to %s",
                  resolved_path.c_str(), default_preset.c_str());
        }
    } else {
        LOG_F(WARNING,
              "No field_config.json found (CLI/HYWK_FIELD_CONFIG//home/booster/etc); using preset "
              "'%s'",
              default_preset.c_str());
    }

    // Environment / CLI overrides (highest priority)
    if (const char* env_half = std::getenv("HYWK_OWN_HALF"); env_half && *env_half) {
        cfg.own_half = (std::atoi(env_half) > 0) ? 1 : -1;
    }
    if (cli_own_half.has_value()) {
        cfg.own_half = (*cli_own_half > 0) ? 1 : -1;
    }
    if (const char* env_sdk_odom = std::getenv("HYWK_USE_SDK_ODOM");
        env_sdk_odom && *env_sdk_odom) {
        cfg.odom_cal.use_sdk_odom = (std::atoi(env_sdk_odom) != 0);
    }
    if (const char* env_leg = std::getenv("HYWK_K1_LEG_HEIGHT"); env_leg && *env_leg) {
        cfg.cam_cal.override_enabled = true;
        cfg.cam_cal.k1_leg_height = std::strtof(env_leg, nullptr);
    }

    validateAndSanitize(cfg.field_params);

    LOG_F(INFO,
          "FieldConfig loaded (%s, preset=%s): %.2fx%.2fm border=%.2f circle=%.2f "
          "penaltyArea=%d(%.2fx%.2f) goalBox=%d(%.2fx%.2f) penaltySpot=%d(%.2f) own_half=%d",
          cfg.loaded_from_file ? cfg.config_path.c_str() : "builtin-fallback",
          cfg.preset_name.c_str(), cfg.field_params.fieldLength, cfg.field_params.fieldWidth,
          cfg.field_params.fieldBorder, cfg.field_params.circleDiameter,
          (int)cfg.field_params.hasPenaltyArea, cfg.field_params.penaltyAreaWidth,
          cfg.field_params.penaltyAreaHeight, (int)cfg.field_params.hasGoalBox,
          cfg.field_params.goalBoxWidth, cfg.field_params.goalBoxHeight,
          (int)cfg.field_params.hasPenaltySpot, cfg.field_params.penaltySpot2Goal, cfg.own_half);

    return cfg;
}
