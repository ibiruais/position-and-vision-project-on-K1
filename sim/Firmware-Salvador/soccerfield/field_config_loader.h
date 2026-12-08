#pragma once

#include <point_3d.h>
#include <soccerfieldinstance.h>

#include <optional>
#include <string>

struct CamCalibrationConfig {
    bool override_enabled = false;
    std::optional<float> k1_leg_height;
    std::optional<float> upper_cam_pitch;
    std::optional<point_3d> cam_neck;
    float head_yaw_offset = 0.0f;
    float head_pitch_offset = 0.0f;
};

struct OdomCalibrationConfig {
    bool use_sdk_odom = true;
    float odom_scale_x = 1.0f;
    float odom_scale_y = 1.0f;
    float sdk_jump_gate_m = 0.20f;
};

struct FieldRuntimeConfig {
    SoccerFieldInstance::Parameter field_params{};
    int own_half = -1;  // -1: own goal at -x; +1: own goal at +x
    std::string preset_name = "adult_size";
    std::string config_path;
    bool loaded_from_file = false;
    CamCalibrationConfig cam_cal{};
    OdomCalibrationConfig odom_cal{};
};

/**
 * Resolve field config path using priority:
 * 1. cli_path (if non-empty)
 * 2. HYWK_FIELD_CONFIG env var
 * 3. /home/booster/etc/field_config.json
 * 4. ./deploy/field_config.json (source-tree fallback)
 */
std::string resolveFieldConfigPath(const std::string& cli_path = "");

/**
 * Load field dimensions, own_half, camera calibration, and odometer calibration
 * from a single JSON configuration file. Falls back safely to default preset
 * (AdultSize in simulation, or KidSize/AdultSize when config is absent) and
 * applies HYWK_OWN_HALF / cli_own_half overrides.
 */
FieldRuntimeConfig loadFieldConfig(const std::string& cli_path = "",
                                   std::optional<int> cli_own_half = std::nullopt,
                                   const std::string& default_preset = "adult_size");
