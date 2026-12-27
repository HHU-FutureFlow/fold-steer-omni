#pragma once
#include <stdbool.h>
#include <stdint.h>

// 两个角度均相对本次展开起点，按小轴编码器正方向计算。
#define SMALL_DEPLOY_MECHANICAL_LIFT_DEG 50.0f
#define SMALL_DEPLOY_RELEASE_DEG 45.0f
#define PITCH_ENCODER_PERIOD_RAD 6.28318530718f
#define PITCH_STOW_MARGIN_RAD 0.02f
#define PITCH_SETTLED_RATE_RAD_S 0.20f
#define BIG_DEPLOY_FINISH_TOL_RAD 0.05f
#define BIG_DEPLOY_STABLE_MS 150U

float PitchEncoderTurnOffset(float raw_angle, float travel_center);
float PitchLiftAssist(float error_rad, float taper_rad, float max_torque);
bool PitchStowSettled(float error_rad, float rate_rad_s, float tolerance_rad);

typedef enum {
    DEPLOY_IDLE, DEPLOY_LIFT_SMALL, DEPLOY_OPEN_BIG, DEPLOY_FINISHED
} PitchDeployPhase;

typedef struct {
    PitchDeployPhase phase;
    float small_target_rad;
    float small_release_rad;
    float big_hold_rad;
    uint32_t stable_since_ms;
    bool timing_open;
} PitchDeploy;

bool PitchOpenStable(PitchDeploy *deploy, uint32_t now_ms, bool feedback_valid,
                     float open_error_rad, float rate_rad_s);
bool PitchDeployUpdate(PitchDeploy *deploy, bool opening, bool feedback_valid,
                       bool big_open, bool big_settled, float small_angle_rad, float big_angle_rad);

typedef struct {
    uint16_t request_id;
    uint8_t park;
    bool committed;
} FoldGate;

// 返回本周期是否允许给 Pitch 下发收起目标。
bool FoldGateUpdate(FoldGate *gate, bool enabled, bool closing, bool pitch_online,
                    bool pitch_open, bool pitch_stowed, bool yaw_parked, uint16_t ack_id);
