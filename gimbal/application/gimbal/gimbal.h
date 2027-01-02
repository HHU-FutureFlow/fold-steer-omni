#pragma once

void GimbalInit(void);
void GimbalTask(void);

extern volatile float pitch_speed_ff_gain;
extern volatile float pitch_acc_ff_gain;
extern volatile float pitch_gravity_mgl;

#ifdef BENCH_PITCH
#include "can_comm.h"
#include "dmmotor.h"
#include "ins_task.h"

/* 台架入口复用正式版的 IMU、小 Pitch 电机和板间发送对象。 */
DMMotorInstance *GimbalBenchMotor(void);
attitude_t *GimbalBenchImu(void);
CANCommInstance *GimbalBenchComm(void);
#endif
