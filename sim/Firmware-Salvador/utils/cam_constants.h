#pragma once

#include <array>
#include <cmath>
#include <point_2d.h>
#include <point_3d.h>

constexpr int cam_width = CAMERA_WIDTH;
constexpr int cam_height = CAMERA_HEIGHT;

constexpr float cam_fov_width = CAMERA_FOV_WIDTH;
constexpr float cam_fov_height = CAMERA_FOV_HEIGHT;

inline float cam_tan_fov_2_width = std::tan(cam_fov_width / 2.f);
inline float cam_tan_fov_2_height = std::tan(cam_fov_height / 2.f);
inline float cam_depth_width = cam_width / 2.f / cam_tan_fov_2_width;
inline float cam_depth_height = cam_height / 2.f / cam_tan_fov_2_height;

#ifdef ROBOT_MODEL_T1

inline float torso_length = 0.41f;
inline float foot_height = 0.045f;

inline float upper_cam_pitch = 0.0f;

// Relative position of upper cam to the neck joint
inline point_3d cam_neck{.07f, 0, .115f};

inline float k1_leg_height = 0.47f;
inline float head_yaw_offset = 0.0f;
inline float head_pitch_offset = 0.0f;

#elif ROBOT_MODEL_K1

inline float torso_length = 0.31f;
inline float foot_height = 0.02f;

#ifdef STUDIO_SIM_CAMERA
inline float upper_cam_pitch = 0.0f;

// K1.xml (Booster Studio): rgbd_camera is mounted on Head_2 centerline at (0.0613, 0, 0.108)
// with horizontal optical axis (quat 0.5 0.5 -0.5 -0.5).
inline point_3d cam_neck{0.0613f, 0.0f, 0.108f};
inline float k1_leg_height = 0.465f;
#else
inline float upper_cam_pitch = 0.244f;

// Relative position of upper cam to the neck joint (runtime-overridable via field_config.json)
inline point_3d cam_neck{.05f, -0.035f, .09f};
inline float k1_leg_height = 0.435f;
#endif

inline float head_yaw_offset = 0.0f;
inline float head_pitch_offset = 0.0f;

#endif
