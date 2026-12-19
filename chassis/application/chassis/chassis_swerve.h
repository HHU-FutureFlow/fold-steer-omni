#pragma once

#include "steering.h"
#include <stdint.h>

/* 每个电机占一位，依次为转向电机 0、转向电机 1、驱动电机 0、驱动电机 1。 */
#define CHASSIS_SWERVE_ALL_MOTORS_ONLINE ((1u << (2u * STEERING_MODULE_CNT)) - 1u)

void ChassisSwerveInit(void);
void ChassisSwerveStop(void);
uint8_t ChassisSwerveMotorOnlineMask(void);
void ChassisSwerveUpdate(const Steering_In_s *command, float dt);
