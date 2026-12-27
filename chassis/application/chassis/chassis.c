#include "chassis.h"
#include "robot_def.h"
#include "power_control.h"
#include "power_meter.h"
#if PM_METER_USE_I2C
#include "power_meter_ina228.h"
#include "i2c.h"
#endif
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include "n630.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
#include "chassis_feedforward.h"

#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

#include "chassis_swerve.h"

#ifdef CHASSIS_BOARD
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm;
attitude_t *Chassis_IMU_data;
#endif

#ifdef ONE_BOARD
static Publisher_t *chassis_pub;
static Subscriber_t *chassis_sub;
#endif

static Chassis_Ctrl_Cmd_s chassis_cmd_recv;
static Chassis_Upload_Data_s chassis_feedback_data;
static referee_info_t *referee_data;
static Referee_Interactive_info_t ui_data;
static SuperCapInstance *cap;
static Steering_In_s previous;
static uint32_t last_tick;

/* 零力停机原因位掩码。记录触发瞬间的数据，便于低频监视器定位间歇掉线。 */
enum
{
    CHASSIS_STOP_NO_FRAME       = 1u << 0,
    CHASSIS_STOP_RX_TIMEOUT     = 1u << 1,
    CHASSIS_STOP_COMM_OFFLINE   = 1u << 2,
    CHASSIS_STOP_ZERO_COMMAND   = 1u << 3,
    CHASSIS_STOP_INVALID_MODE   = 1u << 4,
    CHASSIS_STOP_INVALID_VALUE  = 1u << 5,
    CHASSIS_STOP_MOTOR_OFFLINE  = 1u << 6,
};

volatile struct
{
    uint32_t rx_seq;
    uint32_t rx_age_ms;
    uint8_t comm_online;
    uint8_t motor_online_mask;
    uint32_t received_mode;
    uint32_t stop_reason;
    uint32_t stop_count;
    uint32_t reason_count[7];
    uint32_t last_stop_reason;
    uint32_t last_stop_ms;
    uint32_t last_stop_rx_seq;
    uint32_t last_stop_rx_age_ms;
    uint8_t last_stop_motor_mask;
    uint32_t last_stop_received_mode;
} chassis_stop_debug;

volatile float chassis_spin_target_deg_s;
volatile float chassis_spin_planned_deg_s;

void ChassisInit(void)
{
    SwervePowerInit();
    ChassisSwerveInit();
    ChassisSwerveStop();
    ChassisSpinPlanInit();
    referee_data = UITaskInit(&huart6, &ui_data);

    PowerMeterInit();
#if PM_METER_USE_I2C
    INA228_Init_Config_s ina_cfg = {
        .hi2c = &hi2c2, .addr = INA228_ADDR_DEFAULT,
        .r_shunt = 0.0005f, .i_max = 100.0f, .adc_config = INA228_ADC_CFG_AVG16,
    };
    (void)INA228Init(&ina_cfg);
#endif
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x111,
            .rx_id = 0x112,
        },
    };
    cap = SuperCapInit(&cap_conf);

#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init();
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .daemon_count = 5, // 约 50 ms 无完整控制帧，撤销驱动及放电许可
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf);
#endif

#ifdef ONE_BOARD
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif
}

static PowerDivision_e PowerDivision(uint8_t id)
{
    if (id >= 101U)
        id -= 100U;
    if (id == 1U)
        return PM_DIVISION_HERO;
    return id == 7U ? PM_DIVISION_SENTRY : PM_DIVISION_INFANTRY;
}

// 1 kHz 电机任务计算功率，200 Hz 底盘任务更新反馈，每五拍提交一帧 0x111。
static void UpdatePowerFeedback(void)
{
    static uint8_t divider, last_source, last_level = 1U;
    static PowerDivision_e last_division = PM_DIVISION_INFANTRY;
    enum { NONE, METER, CAP };
    uint8_t source = NONE;
    float measured = 0.0f;
    uint32_t seq = 0;
    SuperCap_Msg_s msg = {0};
    SuperCap_Ctrl_Msg_s tx = {0};
    ext_game_robot_state_t robot = {0};
    ext_power_heat_data_t heat = {0};

    // 中断中更新的报文及样本号需要成对读取。临界区内不做 CAN 发送。
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    RefereePowerStatus status = RefereeGetPowerStatus();
    uint8_t link = referee_data && RefereeIsOnline();
    if (link)
    {
        robot = referee_data->GameRobotState;
        heat = referee_data->PowerHeatData;
    }
    uint8_t cap_online = SuperCapIsOnline(cap, SUPER_CAP_TIMEOUT_MS);
    uint32_t cap_seq = 0;
    if (cap_online)
    {
        msg = SuperCapGet(cap);
        cap_seq = cap->rx_seq;
    }
    PowerMeterFrame_s meter = PowerMeterGet();
    uint8_t meter_ok = PowerMeterIsOnline();
    __set_PRIMASK(mask);

    uint8_t state_ok = link && status.state_valid &&
                       robot.chassis_power_limit > 0 && robot.chassis_power_limit <= 200;
    uint8_t heat_ok = link && status.power_valid;
    if (state_ok)
    {
        last_level = robot.robot_level;
        last_division = PowerDivision(robot.robot_id);
        tx.hp = robot.current_HP;
    }
    if (heat_ok)
        tx.buff_energy = heat.buffer_energy;

    const uint8_t cap_ok = cap_online && msg.fault == 0U &&
                           msg.state >= SUPER_CAP_STATE_HOLD && msg.state <= SUPER_CAP_STATE_DISCHARGE &&
                           msg.remain_pct <= 10000U && msg.vol <= PM_CAP_V_FULL * 100.0f;
    const uint8_t running = chassis_cmd_recv.chassis_mode != CHASSIS_ZERO_FORCE;
    const uint8_t discharge = running && chassis_cmd_recv.cap_discharge == 1U && cap_ok &&
                              msg.vol > PM_CAP_V_DISCHARGE * 100.0f;

    // 2027 协议的 0x0202 不再提供实时功率，实测值只取功率计或超电。
    if (meter_ok && isfinite(meter.power))
    {
        source = METER;
        measured = meter.power;
        seq = meter.seq;
    }
    else if (cap_ok)
    {
        source = CAP;
        measured = msg.power * 0.1f;
        seq = cap_seq;
    }
    if (measured > 0.0f)
        tx.chassis_power_x100 = (uint16_t)(fminf(655.0f, measured) * 100.0f);

    // 不跨测量源拼接 RLS 窗口，也不重复使用同一帧更新参数。
    taskENTER_CRITICAL();
    if (source != last_source)
    {
        PowerControlSetMeasuredPower(0.0f, 0U);
        last_source = source;
    }
    if (source != NONE)
        PowerControlSetMeasuredPowerWithSeq(measured, 1U, seq);
    PowerControlSetRefereeFeedback(state_ok ? robot.chassis_power_limit : 0.0f,
                                   last_level, last_division, tx.buff_energy, state_ok);
    PowerControlSetCapFeedback(msg.level, msg.vol * 0.01f, msg.state, msg.fault, cap_ok);
    PowerControlAllowDischarge(discharge);
    float cmd = PowerControlGetCapCmd();
    taskEXIT_CRITICAL();

    if (++divider < 5U)
        return;
    divider = 0U;
    // 无效、零力或急停仍按周期发送待机帧，避免保留旧放电指令。
    if (running && cap_ok && isfinite(cmd) && (cmd >= 0.0f || discharge))
        tx.cap_cmd = (int16_t)fmaxf(-PM_CAP_DIS_MAX, fminf(PM_CAP_CHG_MAX, cmd));
    uint8_t sent = SuperCapSend(cap, &tx);
    taskENTER_CRITICAL();
    PowerControlCapSent(tx.cap_cmd, sent);
    taskEXIT_CRITICAL();
}

void ChassisTask()
{
    uint32_t stop_reason = 0;
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    // 0x312 分包接收完成时由中断更新，整帧快照避免速度和放电许可来自不同周期。
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t rx_seq = chasiss_can_comm->rx_seq;
    const uint32_t rx_age_ms = rx_seq ? HAL_GetTick() - chasiss_can_comm->rx_ms : UINT32_MAX;
    const uint8_t comm_online = CANCommIsOnline(chasiss_can_comm);
    if (!rx_seq)
        stop_reason |= CHASSIS_STOP_NO_FRAME;
    else if (rx_age_ms >= 30U)
        stop_reason |= CHASSIS_STOP_RX_TIMEOUT;
    if (!comm_online)
        stop_reason |= CHASSIS_STOP_COMM_OFFLINE;
    if (!stop_reason)
        chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
    else
        chassis_cmd_recv = (Chassis_Ctrl_Cmd_s){.chassis_mode = CHASSIS_ZERO_FORCE};
    __set_PRIMASK(irq_mask);
    chassis_stop_debug.rx_seq = rx_seq;
    chassis_stop_debug.rx_age_ms = rx_age_ms;
    chassis_stop_debug.comm_online = comm_online;
#endif

    const uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - last_tick;
    last_tick = now;
    float dt = elapsed && elapsed <= 20 ? 0.001f * elapsed : 0.005f;
    Chassis_Ctrl_Cmd_s *cmd = &chassis_cmd_recv;
    if (!stop_reason)
    {
        chassis_stop_debug.received_mode = cmd->chassis_mode;
        if (cmd->chassis_mode == CHASSIS_ZERO_FORCE)
            stop_reason |= CHASSIS_STOP_ZERO_COMMAND;
        else if (cmd->chassis_mode < CHASSIS_ROTATE || cmd->chassis_mode > CHASSIS_FOLD_TRANSLATE)
            stop_reason |= CHASSIS_STOP_INVALID_MODE;
        if (!isfinite(cmd->vx) || !isfinite(cmd->vy) || !isfinite(cmd->offset_angle))
            stop_reason |= CHASSIS_STOP_INVALID_VALUE;
    }

    const uint8_t motor_mask = ChassisSwerveMotorOnlineMask();
    chassis_stop_debug.motor_online_mask = motor_mask;
    if (motor_mask != CHASSIS_SWERVE_ALL_MOTORS_ONLINE)
        stop_reason |= CHASSIS_STOP_MOTOR_OFFLINE;

    if (stop_reason)
    {
        /* 每种新增的原因分别计数，即使监视器漏采停机瞬间也能追踪。 */
        const uint32_t new_reasons = stop_reason & ~chassis_stop_debug.stop_reason;
        for (uint8_t bit = 0; bit < 7; ++bit)
        {
            if (new_reasons & (1u << bit))
                ++chassis_stop_debug.reason_count[bit];
        }
        if (!chassis_stop_debug.stop_reason)
        {
            ++chassis_stop_debug.stop_count;
            chassis_stop_debug.last_stop_reason = stop_reason;
            chassis_stop_debug.last_stop_ms = now;
            chassis_stop_debug.last_stop_rx_seq = chassis_stop_debug.rx_seq;
            chassis_stop_debug.last_stop_rx_age_ms = chassis_stop_debug.rx_age_ms;
            chassis_stop_debug.last_stop_motor_mask = motor_mask;
            chassis_stop_debug.last_stop_received_mode = chassis_stop_debug.received_mode;
        }
        *cmd = (Chassis_Ctrl_Cmd_s){.chassis_mode = CHASSIS_ZERO_FORCE};
    }
    chassis_stop_debug.stop_reason = stop_reason;

    UpdatePowerFeedback();
    if (cmd->chassis_mode == CHASSIS_ZERO_FORCE)
    {
        ChassisSwerveStop();
        previous = (Steering_In_s){0};
        ChassisSpinPlanInit();
        chassis_spin_target_deg_s = 0.0f;
        chassis_spin_planned_deg_s = 0.0f;
    }
    else
    {
        // 沿用原舵轮底盘的方向约定，按 W 沿 X 轴负方向运动，按 D 沿 Y 轴正方向运动。
        Steering_In_s input = {.vx = -cmd->vy, .vy = cmd->vx,
                               .spin_mode = cmd->chassis_mode == CHASSIS_ROTATE};
        float spin = Steering_SpinRateForRotorRpm(2075.27f) * RAD_2_DEGREE;
        float wz = 0;
        if (cmd->chassis_mode == CHASSIS_ROTATE) wz = spin;
        if (cmd->chassis_mode == CHASSIS_FOLLOW_GIMBAL_YAW)
            wz = fmaxf(-spin, fminf(spin, -1.5f * cmd->offset_angle * fabsf(cmd->offset_angle)));
        chassis_spin_target_deg_s = wz;
        if (cmd->chassis_mode == CHASSIS_FOLD_TRANSLATE)
        {
            // 清掉先前小陀螺或跟随的残余角速度，保持纯平移解算。
            if (chassis_spin_planned_deg_s != 0.0f)
                ChassisSpinPlanInit();
            chassis_spin_planned_deg_s = 0.0f;
        }
        else
            chassis_spin_planned_deg_s = ChassisSpinPlan(wz);
        input.w = chassis_spin_planned_deg_s * DEGREE_2_RAD;
        Steering_RampTranslation(&input, &previous, dt);
        previous = input;
        Steering_ToBodyFrame(&input, cmd->offset_angle);
        ChassisSwerveUpdate(&input, dt);
    }

#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif
}
