#include "motor_task.h"
#include "dji_motor.h"

void MotorControlTask(void)
{
    // 所有 DJI 电机统一注册，分组发送前先对舵轮进行限幅。
    DJIMotorControl();
}
