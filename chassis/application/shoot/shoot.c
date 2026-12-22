#include "shoot.h"
#include "robot_def.h"
#include "dmmotor.h"
#include "can_comm.h"
#include "general_def.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

// CAN2 的 0x002 已用于 Yaw 反馈。以下参数须与拨盘电调 MIT 配置一致。
#define LOADER_CAN_ID 0x004U
#define LOADER_FEEDBACK_ID 0x012U
#define LOADER_VMAX 30.0f
#define LOADER_TMAX 10.0f

// 共用驱动按 Yaw 量程编解码，在应用层将速度和力矩换算到驱动单位。
#define SPEED_SCALE (DM_V_MAX / LOADER_VMAX)
#define TORQUE_SCALE (DM_T_MAX / LOADER_TMAX)

static CANCommInstance *bus;
static DMMotorInstance *loader;
Shoot_Gate_s shoot_gate;

void ShootInit(void)
{
    Motor_Init_Config_s cfg = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = LOADER_CAN_ID,
            .rx_id = LOADER_FEEDBACK_ID,
            .id_type = CAN_ID_STD,
        },
        .controller_param_init_config.speed_PID = {
            .Kp = 0.5f * TORQUE_SCALE / SPEED_SCALE,
            .Ki = 0.1f * TORQUE_SCALE / SPEED_SCALE,
            .Improve = PID_Integral_Limit,
            .IntegralLimit = 0.3f * TORQUE_SCALE,
            .MaxOut = 1.0f * TORQUE_SCALE, // 输出限幅 1 N·m
        },
        .controller_setting_init_config = {
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
        },
    };
    loader = DMMotorInit(&cfg);
    DMMotorStop(loader);

    CANComm_Init_Config_s comm = {
        .can_config = {.can_handle = &hcan1, .tx_id = 0x313, .rx_id = 0x314},
        .recv_data_len = sizeof(Shoot_Ctrl_Cmd_s),
        .send_data_len = sizeof(Shoot_Upload_Data_s),
        .daemon_count = 4,
    };
    bus = CANCommInit(&comm);
}

void ShootTask(void)
{
    Shoot_Ctrl_Cmd_s cmd = {0};
    Shoot_Upload_Data_s status = {0};
    CANInstance *can = loader->motor_can_instace;

    // 同一帧内读取指令和电机反馈，避免 CAN 中断更新到一半。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t fresh = bus->rx_seq && HAL_GetTick() - bus->rx_ms < 30U && CANCommIsOnline(bus);
    if (fresh)
        memcpy(&cmd, CANCommGet(bus), sizeof(cmd));
    DM_Motor_Measure_s fb = loader->measure;
    uint8_t valid = can->rx_len == 8 && DaemonIsOnline(loader->motor_daemon) &&
                    (can->rx_buff[0] & 0x0f) == LOADER_CAN_ID;
    uint8_t enabled = (can->rx_buff[0] >> 4) == 1;
    __set_PRIMASK(mask);

    uint8_t run = fresh && valid && enabled && cmd.shoot_mode == SHOOT_ON &&
                  cmd.friction_mode == FRICTION_ON && cmd.load_mode == LOAD_BURSTFIRE &&
                  isfinite(cmd.shoot_rate) && cmd.shoot_rate > 0.0f;
    float speed = run ? fminf(20.0f, cmd.shoot_rate * (PI2 / NUM_PER_CIRCLE)) : 0.0f;

    taskENTER_CRITICAL();
    if (run)
    {
        DMMotorSetRef(loader, speed * SPEED_SCALE);
        DMMotorEnable(loader);
        status.loader_current_ref = loader->speed_PID.Output / TORQUE_SCALE;
    }
    else
    {
        DMMotorStop(loader);
        DMMotorSetRef(loader, 0.0f);
        loader->speed_PID.Iout = 0.0f;
    }
    taskEXIT_CRITICAL();

    if (valid)
    {
        status.loader_angle = fb.position * RAD_2_DEGREE;
        status.loader_speed = fb.velocity / SPEED_SCALE * RAD_2_DEGREE;
        status.loader_current = fb.torque / TORQUE_SCALE;
    }
    shoot_gate.can_online = fresh;
    shoot_gate.fric_on = fresh && cmd.friction_mode == FRICTION_ON;
    shoot_gate.loader_speed = status.loader_speed;
    shoot_gate.loading = run && fabsf(fb.velocity / SPEED_SCALE) > 0.1f;
    shoot_gate.fire_active = shoot_gate.loading;
    CANCommSend(bus, (uint8_t *)&status);
}
