// #pragma once
// #include <stdint.h>

// // 沿用原舵轮机构的电机绝对机械角，单位为 rad。
// #define BIG_MIN_RAD    (-4.00f)
// #define BIG_MAX_RAD    (-1.21f)
// #define BIG_STOW_RAD   (-3.90f)
// #define BIG_OPEN_RAD   (-1.25f)
// #define SMALL_MIN_RAD  0.83f
// #define SMALL_MAX_RAD  2.91f
// #define SMALL_STOW_RAD 1.044f

// typedef enum { FOLD_IDLE, FOLD_OPEN, FOLD_CLOSE } FoldRequest;
// typedef enum {
//     FOLD_DISABLED, FOLD_STARTING, FOLD_HOLDING, FOLD_DEPLOYING,
//     FOLD_SETTLING, FOLD_WORKING, FOLD_YAW_ALIGNING, FOLD_YAW_READY,
//     FOLD_STOWING, FOLD_STOWED, FOLD_FAULT
// } FoldPhase;
// typedef enum {
//     FOLD_OK, FOLD_UNCALIBRATED, FOLD_AXIS_LOST, FOLD_IMU_LOST,
//     FOLD_YAW_LOST, FOLD_TIMEOUT, FOLD_LIMIT, FOLD_INVALID
// } FoldFault;

// typedef struct {
//     uint32_t ms;
//     uint8_t enabled, request, pair_ready, imu_valid, yaw_online, parked, motor_fault;
//     uint16_t ack;
//     float big, small, big_rate, small_rate, pitch, pitch_rate, target_pitch;
// } FoldInput;
// typedef struct {
//     FoldPhase phase;
//     FoldFault fault;
//     uint32_t since, last, stable_at;
//     uint16_t token;
//     uint8_t timing, park, imu_control, hold_valid;
//     float big_ref, small_ref;
// } FoldState;

// void FoldingTask(FoldState *s, const FoldInput *in);
