#pragma once

void GimbalInit(void);
void GimbalTask(void);

extern volatile float yaw_speed_ff_gain;
extern volatile float yaw_acc_ff_gain;

extern volatile float yaw_angle_kp;
extern volatile float yaw_angle_ki;
extern volatile float yaw_angle_kd;
extern volatile float yaw_angle_i_limit;
extern volatile float yaw_angle_out_limit;
extern volatile float yaw_speed_kp;
extern volatile float yaw_speed_ki;
extern volatile float yaw_speed_kd;
extern volatile float yaw_speed_i_limit;
extern volatile float yaw_speed_out_limit;

extern volatile float yaw_friction_nm;
extern volatile float yaw_friction_viscous_nm_per_dps;
extern volatile float yaw_reverse_extra_nm;
extern volatile float yaw_reverse_time_ms;
extern volatile float yaw_friction_deadband_dps;

#ifdef BENCH_YAW
#include "can_comm.h"
#include "dmmotor.h"

/* 台架入口复用正式版的 Yaw 电机和云台 IMU 接收通道。 */
DMMotorInstance *GimbalBenchMotor(void);
CANCommInstance *GimbalBenchComm(void);
#endif
