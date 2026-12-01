#pragma once
/**
 * ============================================================================
 * Cursorial Spiky Lizard Robot — Real-Time Running Diagonal-Trot Gait Engine
 * ============================================================================
 * Exact C++17 counterpart of lizard_robot_v2/gait_controller.py
 * (compute_running_trot_targets), plus closed-loop MPU-6050 yaw-rate damping.
 */

#include <math.h>
#include "robot_config.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct GaitCommand {
    float cadence_hz    = 2.5f;   // Stride frequency [0.25 .. 4.0 Hz]
    float steer_deg     = 0.0f;   // Differential turn command [-25 .. +25 deg]
    float tail_amp_deg  = 16.0f;  // Traveling tail S-wave amplitude [0 .. 20 deg]
    float theta_max_deg = GAIT_THETA_MAX_DEG; // Nominal 26.0 deg (<= 32.0 deg limit)
    float beta          = 0.50f;  // Duty factor
    float kp_yaw_rate   = 0.08f;  // Closed-loop IMU gyro_z damping (deg / (deg/s))
};

struct LizardJointTargets {
    // Hip yaw angles [rad] (4x base CAD MG90S hip actuators)
    float fl_hip_yaw_rad = 0.0f;
    float fr_hip_yaw_rad = 0.0f;
    float rl_hip_yaw_rad = 0.0f;
    float rr_hip_yaw_rad = 0.0f;

    // Hip lift angles [rad] (active on PCA9685 21-DOF upgrade)
    float fl_hip_lift_rad = 0.0f;
    float fr_hip_lift_rad = 0.0f;
    float rl_hip_lift_rad = 0.0f;
    float rr_hip_lift_rad = 0.0f;

    // 2-DOF leveling ankles [rad]
    float fl_ankle_yaw_rad  = 0.0f;
    float fl_ankle_roll_rad = 0.0f;
    float fr_ankle_yaw_rad  = 0.0f;
    float fr_ankle_roll_rad = 0.0f;
    float rl_ankle_yaw_rad  = 0.0f;
    float rl_ankle_roll_rad = 0.0f;
    float rr_ankle_yaw_rad  = 0.0f;
    float rr_ankle_roll_rad = 0.0f;

    // Neck & 4-segment articulated spiky tail [rad]
    float neck_rad = 0.0f;
    float tail_rad[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    bool stance_pair_a = true; // FL + RR
    bool stance_pair_b = false; // FR + RL
};

inline float degToRad(float d) { return d * static_cast<float>(M_PI) / 180.0f; }
inline float radToDeg(float r) { return r * 180.0f / static_cast<float>(M_PI); }
inline float clampFloat(float v, float lo, float hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }

inline void computeDiagonalPhase(
    float u_norm,
    float beta,
    float& stride_fwd,
    float& lift_rad,
    bool& in_stance
) {
    float u = fmodf(u_norm, 1.0f);
    if (u < 0.0f) u += 1.0f;

    if (u < beta) {
        const float s = u / beta;
        stride_fwd = cosf(static_cast<float>(M_PI) * s);
        lift_rad   = -0.035f * sinf(static_cast<float>(M_PI) * s);
        in_stance  = true;
    } else {
        const float w = (u - beta) / (1.0f - beta);
        stride_fwd = -cosf(static_cast<float>(M_PI) * w);
        lift_rad   = +0.24f * sinf(static_cast<float>(M_PI) * w);
        in_stance  = false;
    }
}

/**
 * Compute all 21 joint targets [rad] matching lizard_robot_v2/gait_controller.py.
 * Pass gyro_z_dps = 0.0f for open-loop match, or live MPU-6050 Z gyro rate
 * for active yaw stabilization on slippery floors.
 */
inline LizardJointTargets computeRunningTrotTargets(
    float t_sec,
    const GaitCommand& cmd,
    float gyro_z_dps = 0.0f,
    bool enable_ramp = true
) {
    LizardJointTargets out{};

    const float ramp = enable_ramp ? clampFloat(t_sec / 0.30f, 0.0f, 1.0f) : 1.0f;
    const float cadence = (cmd.cadence_hz < 0.25f) ? 0.25f : cmd.cadence_hz;
    const float u = fmodf(t_sec * cadence, 1.0f);

    float stride_a = 0.0f, lift_a = 0.0f;
    float stride_b = 0.0f, lift_b = 0.0f;
    computeDiagonalPhase(u, cmd.beta, stride_a, lift_a, out.stance_pair_a);
    computeDiagonalPhase(u + 0.5f, cmd.beta, stride_b, lift_b, out.stance_pair_b);

    const float theta_max = degToRad(clampFloat(cmd.theta_max_deg * ramp, 0.0f, HIP_MAX_DEG));
    const float yaw_fb_deg = -cmd.kp_yaw_rate * gyro_z_dps;
    const float steer_clamped = clampFloat((cmd.steer_deg + yaw_fb_deg) * ramp, -STEER_MAX_DEG, STEER_MAX_DEG);
    const float steer_norm = steer_clamped / STEER_MAX_DEG;

    const float amp_left  = theta_max * (1.0f - 0.55f * steer_norm);
    const float amp_right = theta_max * (1.0f + 0.55f * steer_norm);

    const float max_hip_rad = degToRad(HIP_MAX_DEG);

    // Pair A = (FL, RR); Pair B = (FR, RL)
    out.fl_hip_yaw_rad = clampFloat(-amp_left  * stride_a, -max_hip_rad, max_hip_rad);
    out.fl_hip_lift_rad = +lift_a * ramp;
    out.rr_hip_yaw_rad = clampFloat(+amp_right * stride_a, -max_hip_rad, max_hip_rad);
    out.rr_hip_lift_rad = -lift_a * ramp;

    out.fr_hip_yaw_rad = clampFloat(+amp_right * stride_b, -max_hip_rad, max_hip_rad);
    out.fr_hip_lift_rad = -lift_b * ramp;
    out.rl_hip_yaw_rad = clampFloat(-amp_left  * stride_b, -max_hip_rad, max_hip_rad);
    out.rl_hip_lift_rad = +lift_b * ramp;

    // 2-DOF leveling ankle targets
    out.fl_ankle_yaw_rad  = -out.fl_hip_yaw_rad;
    out.fl_ankle_roll_rad = -out.fl_hip_lift_rad;
    out.fr_ankle_yaw_rad  = -out.fr_hip_yaw_rad;
    out.fr_ankle_roll_rad = -out.fr_hip_lift_rad;
    out.rl_ankle_yaw_rad  = -out.rl_hip_yaw_rad;
    out.rl_ankle_roll_rad = -out.rl_hip_lift_rad;
    out.rr_ankle_yaw_rad  = -out.rr_hip_yaw_rad;
    out.rr_ankle_roll_rad = -out.rr_hip_lift_rad;

    // Active head scan + look into turn
    const float max_neck_rad = degToRad(NECK_MAX_DEG);
    out.neck_rad = clampFloat(
        degToRad(steer_clamped * 0.6f) + degToRad(5.0f * ramp) * sinf(2.0f * static_cast<float>(M_PI) * u),
        -max_neck_rad,
        max_neck_rad
    );

    // Traveling reptilian S-wave across 4 spiky tail vertebrae
    const float tail_amp_rad = degToRad(clampFloat(cmd.tail_amp_deg * ramp, 0.0f, TAIL_MAX_DEG));
    const float steer_tail   = degToRad(steer_clamped * 0.35f);
    const float max_tail_rad = degToRad(TAIL_MAX_DEG);
    for (int k = 0; k < 4; ++k) {
        const float wave = -tail_amp_rad * sinf(2.0f * static_cast<float>(M_PI) * u - 0.55f * static_cast<float>(k)) - steer_tail;
        out.tail_rad[k] = clampFloat(wave, -max_tail_rad, max_tail_rad);
    }
    return out;
}
