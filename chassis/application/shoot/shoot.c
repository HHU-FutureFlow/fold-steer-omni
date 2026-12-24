#include "shoot.h"
#include "robot_def.h"
#include "dm4340.h"
#include "controller.h"
#include "can_comm.h"
#include "general_def.h"
#include <math.h>
#include <string.h>

#define LOADER_ENABLE_INTERVAL_MS 200U

static CANCommInstance *bus;
static DM4340Instance *loader;
static PIDInstance speed_pid;
Shoot_Gate_s shoot_gate;

void ShootInit(void)
{
    DM4340_Init_Config_s cfg = {
        .can_handle = &hcan2,
        .tx_id = 0x004,
        .rx_id = 0x014,
    };
    loader = DM4340Init(&cfg);

    // DM4340 驱动直接使用输出轴 rad/s 和 N·m。
    PID_Init_Config_s speed_cfg = {
        .Kp = 1.0f,
        .Ki = 0.1f,
        .Improve = PID_Integral_Limit,
        .IntegralLimit = 0.3f,
        .MaxOut = 3.0f,
    };
    PIDInit(&speed_pid, &speed_cfg);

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
    static uint8_t requested;
    static uint32_t last_enable_ms;
    if (!bus || !loader)
        return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    uint8_t fresh = bus->rx_seq && now - bus->rx_ms < 30U && CANCommIsOnline(bus);
    if (fresh)
        memcpy(&cmd, CANCommGet(bus), sizeof(cmd));
    DM4340_Measure_s fb = loader->measure;
    __set_PRIMASK(mask);

    uint8_t valid = fb.rx_count && now - fb.last_rx_ms < 50U;
    uint8_t want = fresh && cmd.shoot_mode == SHOOT_ON &&
                   cmd.friction_mode == FRICTION_ON && cmd.load_mode == LOAD_BURSTFIRE &&
                   isfinite(cmd.shoot_rate) && cmd.shoot_rate > 0.0f;
    //有效拨弹请求期间持续补发使能，已运行时本周期仍发送力矩帧。
    uint8_t fault = valid && fb.state > 1;
    uint8_t enable_due = want && !fault &&
                         (!requested || now - last_enable_ms >= LOADER_ENABLE_INTERVAL_MS);
    if (enable_due)
    {
        DM4340Enable(loader);
        last_enable_ms = now;
    }

    uint8_t run = want && requested && valid && fb.state == 1;
    if (run)
    {
        float speed = fminf(20.0f, cmd.shoot_rate * (PI2 / NUM_PER_CIRCLE));
        status.loader_current_ref = PIDCalculate(&speed_pid, fb.velocity_rad_s, speed);
        DM4340SetTorque(loader, status.loader_current_ref);
    }
    else
    {
        // 等待反馈期间保持积分为零，避免停机时间计入下一次调节。
        PIDCalculate(&speed_pid, 0.0f, 0.0f);
        speed_pid.Iout = 0.0f;
        // 撤销请求、板间超时或电机故障时主动失能。
        if (fault || (!want && (requested || (valid && fb.state == 1))))
            DM4340Disable(loader);
        else if (want && !enable_due)
            DM4340SetTorque(loader, 0.0f);
    }
    requested = want && !fault;

    if (valid)
    {
        status.loader_angle = fb.position_rad * RAD_2_DEGREE;
        status.loader_speed = fb.velocity_rad_s * RAD_2_DEGREE;
        status.loader_current = fb.torque_nm;
    }
    shoot_gate.can_online = fresh;
    shoot_gate.fric_on = fresh && cmd.friction_mode == FRICTION_ON;
    shoot_gate.loader_speed = status.loader_speed;
    shoot_gate.loading = run && fabsf(fb.velocity_rad_s) > 0.1f;
    shoot_gate.fire_active = shoot_gate.loading;
    CANCommSend(bus, (uint8_t *)&status);
}
