// app
#include "robot_def.h"

#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "sp_protocol.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <stdlib.h>

// 裁判系统真实弹速反馈(m/s), 定义于 referee_task.c, 取值自裁判 0x0207 ShootData.initial_speed
extern volatile float dbg_bullet_speed;

// VarScope 观测变量: 视觉SP下发 yaw 命令(deg)
volatile float dbg_vision_yaw_cmd = 0.0f;
// VarScope：选中视觉档、向上位机请求视觉、实际采纳视觉帧，三者可能不同。
volatile uint8_t dbg_vision_requested, dbg_vision_tx_mode, dbg_vision_applied;
// 上位机最近下发的 mode（-1 表示还没收到有效帧）和原始 yaw。
volatile float dbg_vision_mode = -1.0f;
volatile float dbg_vision_yaw_raw = 0.0f;
// VarScope 观测变量: 视觉SP下发 pitch 原始值(rad) / 按 VISION_PITCH_SIGN 变换后转deg的命令(deg)
volatile float dbg_vision_pitch = 0.0f;
volatile float dbg_vision_pitch_cmd = 0.0f;
// VarScope 帧龄观测: 距上一帧有效视觉SP帧的毫秒数
extern volatile uint32_t sp_rx_tick_ms;
extern uint32_t HAL_GetTick(void);
volatile float dbg_vision_frame_age_ms = 0.0f;
// VarScope 实测接收频率桥接: 上位机→云台 SP 帧的实际到达频率 / 帧间隔 / 最坏间隔
//  sp_rx_freq_hz     1s 窗口平均频率(Hz), 直接读这个就是"实际下发频率"
//  sp_rx_dt_ms       相邻有效帧间隔(ms), 抖动/粘帧观察
//  sp_rx_dt_max_ms   窗口内最大帧间隔(ms), 最坏丢帧观察
extern volatile float sp_rx_freq_hz;
extern volatile float sp_rx_dt_ms;
extern volatile float sp_rx_dt_max_ms;
extern volatile uint32_t sp_rx_frame_cnt;
volatile float dbg_vision_rx_freq_hz = 0.0f;
volatile float dbg_vision_rx_dt_ms = 0.0f;
volatile float dbg_vision_rx_dt_max_ms = 0.0f;
volatile uint32_t dbg_vision_rx_frame_cnt = 0;
// VarScope 观测变量: 视觉SP下发 yaw 速度前馈(deg/s, 已按 VISION_YAW_SIGN 取反) / 加速度前馈(rad/s^2, 已取反)
volatile float dbg_vision_yaw_vel = 0.0f;
volatile float dbg_vision_yaw_acc = 0.0f;
// Pitch 速度单位 deg/s，加速度单位 rad/s^2。
volatile float dbg_vision_pitch_vel = 0.0f;
volatile float dbg_vision_pitch_acc = 0.0f;

#include "folding.h"
#include <math.h>

static float LimitPitchTarget(float pitch_target)
{
    if (pitch_target > PITCH_MAX_ANGLE)
        return PITCH_MAX_ANGLE;
    if (pitch_target < PITCH_MIN_ANGLE)
        return PITCH_MIN_ANGLE;
    return pitch_target;
}

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态
static uint8_t swd_released; // 上电或急停后，先看到 SwD 关闭才允许重新开启

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
static uint8_t keyboard_shoot_allowed;
static uint8_t keyboard_shoot_last_key_count;
#if REMOTE_SRC_VIDEO_LINK
static uint8_t video_keyboard_active;
static uint8_t video_keyboard_r_count_at_entry;
static uint8_t video_fold_requested;
static uint8_t video_fold_b_count, video_fold_x_count;
#endif
volatile uint8_t keyboard_shoot_fire_active;

void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
#if REMOTE_SRC_VIDEO_LINK
    RemoteDataInit(&huart6);   // 图传链路(VT13/VT03)数据帧, huart6 921600 8N1
#else
    RemoteControlInit(&huart3); // SBUS, 需反相器(自研板 dbus 协议串口)
#endif


    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
#if REMOTE_SRC_VIDEO_LINK || REMOTE_CONTROL_USE_SBUS
    robot_state = ROBOT_STOP; // 首帧不能自动解锁
#else
    robot_state = ROBOT_READY;
#endif
}

static float last_gimbal_offset_deg;
static uint8_t gimbal_offset_valid;

static void CalcOffsetAngle(void)
{
    if (gimbal_fetch_data.yaw_online)
    {
        last_gimbal_offset_deg =
            remainderf(gimbal_fetch_data.yaw_motor_single_round_angle - YAW_FORWARD_DEG, 360.0f);
        gimbal_offset_valid = 1;
    }
    chassis_cmd_send.offset_angle = gimbal_fetch_data.yaw_online ? last_gimbal_offset_deg : 0.0f;
}


#define RC_STICK_DEADZONE 20
// VrB (CH6) 超过阈值进入视觉自瞄，阈值待实车确认。
#define RC_VISION_VRB_THRESHOLD 300

static void ApplySticks(const int16_t *ch)
{
    if (abs(ch[RC_SBUS_CH_LEFT_X]) > RC_STICK_DEADZONE)
        gimbal_cmd_send.yaw -= 0.001f * ch[RC_SBUS_CH_LEFT_X];
    if (abs(ch[RC_SBUS_CH_LEFT_Y]) > RC_STICK_DEADZONE)
        gimbal_cmd_send.pitch += 0.001f * ch[RC_SBUS_CH_LEFT_Y];

    const int16_t right_x = ch[RC_SBUS_CH_RIGHT_X];
    const int16_t right_y = ch[RC_SBUS_CH_RIGHT_Y];
    chassis_cmd_send.vx = abs(right_x) > RC_STICK_DEADZONE ? 30.0f * right_x : 0.0f;
    chassis_cmd_send.vy = abs(right_y) > RC_STICK_DEADZONE ? 30.0f * right_y : 0.0f;
}

// 返回本拍是否选择视觉。两种控制来源共用 SwC 收起和 SwB 底盘逻辑。
static uint8_t RemoteControlSet(const RC_ctrl_t *input)
{
    const int8_t swc = input->rc.sw[RC_SBUS_SW_SWC];
    const int16_t *ch = input->rc.ch;

    // SwB 下拨开启小陀螺，上拨恢复 SwC 选择的底盘模式，不改变云台档位。
    gimbal_cmd_send.gimbal_mode = swc == -1 ? GIMBAL_FOLD_MODE : GIMBAL_GYRO_MODE;
    chassis_cmd_send.chassis_mode = swc == 1 ? CHASSIS_NO_FOLLOW : CHASSIS_FOLLOW_GIMBAL_YAW;
    if (input->rc.sw[RC_SBUS_SW_SWB] == -1)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
    }

    if (ch[RC_SBUS_CH_VRB] > RC_VISION_VRB_THRESHOLD)
    {
        chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0.0f;
        return 1;
    }
    ApplySticks(ch);

    // SwD 是 CH10 拨杆。SwB 不再参与摩擦轮使能。
    const int8_t swd = input->rc.sw[RC_SBUS_SW_SWD];
    if (swd == 1)
        swd_released = 1;
    const uint8_t friction_on = swd_released && swd == -1;
    shoot_cmd_send.friction_mode = friction_on ? FRICTION_ON : FRICTION_OFF;
    shoot_cmd_send.shoot_mode = friction_on ? SHOOT_ON : SHOOT_OFF;
    // SwD 通过上电/急停保护后，同时启动摩擦轮和拨盘。
    shoot_cmd_send.load_mode = friction_on ? LOAD_BURSTFIRE : LOAD_STOP;
    shoot_cmd_send.shoot_rate = friction_on ? 16.0f : 0.0f;
    return 0;
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet(const RC_ctrl_t *input)
{
    uint8_t key_count;
    float keyboard_speed;

#if !REMOTE_SRC_VIDEO_LINK
    if (switch_is_down(input->rc.switch_right)) // 右侧开关状态[下],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(input->rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FOLD_MODE;
    }
#endif
    gimbal_cmd_send.yaw -= (float)input->mouse.x / 660 * 10; // 系数待测
    gimbal_cmd_send.pitch += (float)input->mouse.y / 660 * 10;

    switch (input->key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (input->key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    uint8_t r_count = input->key_count[KEY_PRESS][Key_R];
#if REMOTE_SRC_VIDEO_LINK
    // 进入图传键盘档时从状态 1 开始，之后每按一次 R 切换底盘模式。
    r_count = (uint8_t)(r_count - video_keyboard_r_count_at_entry + 1);
#endif
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    chassis_cmd_send.chassis_mode = r_count % 2 ? CHASSIS_NO_FOLLOW : CHASSIS_ROTATE;
    switch (input->key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (input->key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    key_count = input->key_count[KEY_PRESS][Key_G]; // 切换发弹许可模式，上电后默认关闭发弹，按G后解锁发弹。

    keyboard_speed = KEYBOARD_CHASSIS_BASE_SPEED *
                     (float)chassis_cmd_send.chassis_speed_buff * 0.01f;
    chassis_cmd_send.cap_discharge = input->key[KEY_PRESS].shift ? 1U : 0U;
    if (chassis_cmd_send.cap_discharge)
        keyboard_speed *= KEYBOARD_SHIFT_SPEED_SCALE;

    chassis_cmd_send.vx = input->key[KEY_PRESS].a * keyboard_speed -
                          input->key[KEY_PRESS].d * keyboard_speed;
    chassis_cmd_send.vy = input->key[KEY_PRESS].s * keyboard_speed -
                          input->key[KEY_PRESS].w * keyboard_speed;

    if (key_count != keyboard_shoot_last_key_count)
    {
#if REMOTE_SRC_VIDEO_LINK
        // 解锁时必须先松开鼠标左键，避免解锁即启动拨盘。
        if (keyboard_shoot_allowed || !input->mouse.press_l)
#endif
            keyboard_shoot_allowed = !keyboard_shoot_allowed;
    }
    keyboard_shoot_last_key_count = key_count;

    keyboard_shoot_fire_active = 0;
    if (!keyboard_shoot_allowed)
    {
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    else if (input->mouse.press_l)
    {
        // The left mouse button reuses the friction-wheel start action and adds feeding.
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = 8;
        keyboard_shoot_fire_active = 1;
    }
    else
    {
        // F controls pre-spin; feeding is only enabled by the left mouse button.
        shoot_cmd_send.shoot_mode = shoot_cmd_send.friction_mode == FRICTION_ON
                                         ? SHOOT_ON
                                         : SHOOT_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
}

/**
 * @brief 视觉自瞄。视觉端经 SP 下发
 *        yaw/pitch 为【世界系绝对角度】(含目标角与机械偏差补偿, 视觉端已用云台四元数
 *        旋转融合当前姿态), 故直接作为云台/底盘目标下发, 禁止再叠加自身 INS 基准
 *        (绝对角 + INS 会双倍偏). 符号仍在消费口取反(见 VISION_YAW_SIGN).
 *        yaw 得到云台绝对目标后经 CAN1 0x350 发底盘板执行(底盘 yaw 环跟随该角度);
 *        pitch 云台板本地闭环(经 gimbal_cmd_send.pitch 送至云台角度环).
 *        图传中档选择视觉，右侧功能键仅选择底盘模式。
 */
static void VisionAimSet(const SP_VisionToGimbal_t *rx_sp)
{
    // 桌面版的 yaw 角度方向和速度、加速度方向分别定义。
    static const float VISION_YAW_SIGN = -1.0f;
    static const float VISION_PITCH_SIGN = 1.0f;
    // yaw 角度命令符号: 由 -1(取反) 翻为 +1(不取反).
    //   仅作用于 gimbal_cmd_send.yaw 角度项; yaw_vel/yaw_acc 前馈仍用 VISION_YAW_SIGN,
    //   不随本次改动翻转, 避免影响已标定的前馈方向.
    static const float VISION_YAW_ANGLE_SIGN = -1.0f;

    // yaw: 绝对目标(rad -> deg)直接下发, 由底盘板执行; 视觉已含当前姿态融合, 不再叠 INS
    gimbal_cmd_send.yaw = VISION_YAW_ANGLE_SIGN * rx_sp->yaw * RAD_2_DEGREE;
    dbg_vision_yaw_cmd = VISION_YAW_ANGLE_SIGN * rx_sp->yaw * RAD_2_DEGREE; // VarScope: 视觉SP下发yaw命令(deg)
   
    gimbal_cmd_send.yaw_vel = VISION_YAW_SIGN * rx_sp->yaw_vel * RAD_2_DEGREE;
    gimbal_cmd_send.yaw_acc = VISION_YAW_SIGN * rx_sp->yaw_acc;
    dbg_vision_yaw_vel = gimbal_cmd_send.yaw_vel; // deg/s(已取反)
    dbg_vision_yaw_acc = gimbal_cmd_send.yaw_acc; // rad/s^2(已取反)
    // pitch: 绝对目标(rad -> deg)直接下发, ; 不再叠 INS.Pitch
    //        软件限幅由云台 app(gyro_fdb PITCH)统一处理; 方向按 VISION_PITCH_SIGN(当前 +1, 不取反)
    gimbal_cmd_send.pitch = VISION_PITCH_SIGN * rx_sp->pitch * RAD_2_DEGREE;
    gimbal_cmd_send.pitch_vel = VISION_PITCH_SIGN * rx_sp->pitch_vel * RAD_2_DEGREE; 
    //   门控/限幅后注入末端电流前馈(CURRENT_FEEDFORWARD), 同样不做 rad->deg.
    gimbal_cmd_send.pitch_acc = VISION_PITCH_SIGN * rx_sp->pitch_acc; // rad/s^2, 仅保留协议值
    // VarScope: 记录实际下发的 pitch 前馈量(与 gimbal_cmd_send 同源, 便于与云台侧
    dbg_vision_pitch_vel = gimbal_cmd_send.pitch_vel; // deg/s(已含 VISION_PITCH_SIGN)
    dbg_vision_pitch_acc = gimbal_cmd_send.pitch_acc; // rad/s^2(已含 VISION_PITCH_SIGN)
    dbg_vision_pitch_cmd = VISION_PITCH_SIGN * rx_sp->pitch * RAD_2_DEGREE;                // VarScope: 视觉SP下发pitch命令(deg)

#if !REMOTE_SRC_VIDEO_LINK
    // 图传仅允许键盘档发射，视觉档不授予发射许可。
    if (rx_sp->mode == 2)
    {
        // 视觉端已判定可开火(tracking 且 plan.fire): 摩擦轮预转 + 拨弹连发
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.shoot_rate = 8;
        shoot_cmd_send.bullet_speed = SMALL_AMU_30; // 自瞄固定 18m/s 弹速档(摩擦轮 FRICTION_SPEED_REF_18 = 20000 deg/s)
    }
#endif
}

static void UpdateVisionControl(uint8_t requested, uint8_t was_gyro)
{
    static uint8_t enabled_last_tick;
    static uint32_t entry_frame;
    // 反馈来自上一拍。刚解除急停或刚离开折叠时，先让云台检查展开状态。
    const uint8_t enabled = requested && robot_state == ROBOT_READY && was_gyro &&
        gimbal_cmd_send.gimbal_mode == GIMBAL_GYRO_MODE &&
        !gimbal_fetch_data.fold_state && !gimbal_fetch_data.pitch_deploying;

    // 即使视觉尚未回包也要先上报请求，避免两端相互等待。
    SPProtocolSetMode(enabled);
    dbg_vision_requested = requested;
    dbg_vision_tx_mode = enabled;

    // USB 回调会覆盖同一个缓冲区，帧号、模式和指令必须取自同一帧。
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const SP_VisionToGimbal_t *latest = SPProtocolGetRecv();
    const SP_VisionToGimbal_t frame = latest ? *latest : (SP_VisionToGimbal_t){0};
    const uint32_t seq = sp_rx_frame_cnt;
    const uint32_t tick = sp_rx_tick_ms;
    const uint8_t online = SPProtocolIsOnline();
    __set_PRIMASK(mask);

    if (enabled && !enabled_last_tick)
        entry_frame = seq;
    enabled_last_tick = enabled;
    dbg_vision_mode = latest ? (float)frame.mode : -1.0f;
    dbg_vision_yaw_raw = frame.yaw;
    dbg_vision_pitch = frame.pitch;
    dbg_vision_frame_age_ms = latest ? (float)(HAL_GetTick() - tick) : -1.0f;
    dbg_vision_rx_frame_cnt = seq;
    dbg_vision_applied = 0;
    if (!requested)
        return;

    // 过渡、待机、离线或尚未收到切档后的新帧时，不沿用旧发射命令。
    shoot_cmd_send = (Shoot_Ctrl_Cmd_s){.shoot_mode = SHOOT_OFF,
        .friction_mode = FRICTION_OFF, .load_mode = LOAD_STOP};
    if (enabled && latest && online && seq != entry_frame &&
        (frame.mode == 1 || frame.mode == 2))
    {
        VisionAimSet(&frame);
        dbg_vision_applied = 1;
    }
}

// 急停和失联时每拍都发送停止指令，保留角度目标但禁止输入继续累加。
static void StopOutputs(void)
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    keyboard_shoot_fire_active = 0;
#if REMOTE_SRC_VIDEO_LINK
    video_keyboard_active = 0;
    keyboard_shoot_allowed = 0;
#endif
    swd_released = 0;
}

#if REMOTE_CONTROL_USE_SBUS && !REMOTE_SRC_VIDEO_LINK
#define VRA_RESUME_THRESHOLD 300
#define VRA_CENTER_WINDOW    50
typedef enum { WAIT_CENTER, WAIT_HIGH, WAIT_RETURN } ResumePhase;
static ResumePhase resume_phase;

static uint8_t SbusResumeRequested(const RC_ctrl_t *input, uint8_t online)
{
    const int16_t *ch = input->rc.ch;
    const int16_t dial = input->rc.dial;
    // 确认过程必须全程在线、SwA 解除、SwB 上拨关闭小陀螺、两摇杆回中。
    if (!online || input->rc.sw[RC_SBUS_SW_SWA] != -1 ||
        input->rc.sw[RC_SBUS_SW_SWB] != 1 ||
        abs(ch[RC_SBUS_CH_LEFT_X]) > RC_STICK_DEADZONE ||
        abs(ch[RC_SBUS_CH_LEFT_Y]) > RC_STICK_DEADZONE ||
        abs(ch[RC_SBUS_CH_RIGHT_X]) > RC_STICK_DEADZONE ||
        abs(ch[RC_SBUS_CH_RIGHT_Y]) > RC_STICK_DEADZONE ||
        dial < -VRA_CENTER_WINDOW)
    {
        resume_phase = WAIT_CENTER;
        return 0;
    }

    // 仅在停机后识别 VrA 中位 → 高位 → 中位的恢复手势。
    if (resume_phase == WAIT_CENTER && abs(dial) <= VRA_CENTER_WINDOW)
        resume_phase = WAIT_HIGH;
    else if (resume_phase == WAIT_HIGH && dial > VRA_RESUME_THRESHOLD)
        resume_phase = WAIT_RETURN;
    else if (resume_phase == WAIT_RETURN && abs(dial) <= VRA_CENTER_WINDOW)
    {
        resume_phase = WAIT_CENTER;
        return 1;
    }
    return 0;
}
#endif

static uint8_t EmergencyHandler(const RC_ctrl_t *input, uint8_t online)
{
#if REMOTE_CONTROL_USE_SBUS && !REMOTE_SRC_VIDEO_LINK
    const uint8_t stop = !online || input->rc.sw[RC_SBUS_SW_SWA] != -1;
    if (robot_state != ROBOT_STOP && stop)
        resume_phase = WAIT_CENTER;
    const uint8_t resume = (robot_state == ROBOT_STOP || stop) &&
                           SbusResumeRequested(input, online);
#elif REMOTE_SRC_VIDEO_LINK
    const uint8_t stop = !online || input->rc.dial > 300 ||
        !(switch_is_up(input->rc.switch_left) || switch_is_mid(input->rc.switch_left) ||
          switch_is_down(input->rc.switch_left));
    // 必须在有效链路上先松开 pause，再按下。断链期间按住不能解锁。
    static uint8_t resume_armed;
    const uint8_t resume = resume_armed && input->rc.pause &&
        abs(input->rc.dial) <= 50 && abs(input->rc.rocker_l_) <= RC_STICK_DEADZONE &&
        abs(input->rc.rocker_l1) <= RC_STICK_DEADZONE &&
        abs(input->rc.rocker_r_) <= RC_STICK_DEADZONE &&
        abs(input->rc.rocker_r1) <= RC_STICK_DEADZONE && !input->key[KEY_PRESS].keys;
    resume_armed = !stop && !input->rc.pause;
#else
    const uint8_t stop = !online || input->rc.dial > 300 ||
                         (!switch_is_up(input->rc.switch_left) && !switch_is_mid(input->rc.switch_left));
    static uint8_t last_resume;
    const uint8_t pressed = switch_is_up(input->rc.switch_right);
    const uint8_t resume = pressed && !last_resume;
    last_resume = pressed;
#endif
    if (!stop && robot_state == ROBOT_READY)
        return 0;

    if (robot_state != ROBOT_STOP)
        LOGERROR("[CMD] emergency stop!");
    robot_state = ROBOT_STOP;
    StopOutputs();

    if (!stop && resume)
    {
        // 小 Pitch 驱动在角度环之前对参考值取反，Yaw 采用 IMU 累计角。
        const attitude_t *imu = &gimbal_fetch_data.gimbal_imu_data;
        if (isfinite(imu->YawTotalAngle) && isfinite(imu->Pitch))
        {
            gimbal_cmd_send.yaw = imu->YawTotalAngle;
            gimbal_cmd_send.pitch = LimitPitchTarget(-imu->Pitch);
            swd_released = input->rc.sw[RC_SBUS_SW_SWD] == 1;
            robot_state = ROBOT_READY;
            LOGINFO("[CMD] reinstate, robot ready");
        }
    }
    return 1; // 确认当拍保持零输出，下一拍才接收操控。
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
    chassis_cmd_send.cap_discharge = 0U;
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // 每拍清空前馈，只有本拍有效的视觉指令可写入新值。
    gimbal_cmd_send.yaw_vel = gimbal_cmd_send.yaw_acc = 0.0f;
    gimbal_cmd_send.pitch_vel = gimbal_cmd_send.pitch_acc = 0.0f;
    dbg_vision_yaw_vel = dbg_vision_yaw_acc = 0.0f;
    dbg_vision_pitch_vel = dbg_vision_pitch_acc = 0.0f;
    RC_ctrl_t input;
    const uint8_t online = RemoteControlRead(&input);
    const uint8_t was_gyro = gimbal_cmd_send.gimbal_mode == GIMBAL_GYRO_MODE;
    const uint8_t stopped = EmergencyHandler(&input, online);
    uint8_t vision_requested = 0;
    if (!stopped)
    {
#if REMOTE_SRC_VIDEO_LINK
        // 脱离只改变底盘跟随关系，云台保持 IMU 闭环，不能用折叠模式代替。
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        chassis_cmd_send.chassis_mode = switch_is_up(input.rc.switch_right) ? CHASSIS_FOLLOW_GIMBAL_YAW :
            switch_is_down(input.rc.switch_right) ? CHASSIS_ROTATE : CHASSIS_NO_FOLLOW;
        chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0.0f;
        if (switch_is_down(input.rc.switch_left))
        {
            const int16_t sticks[] = {
                [RC_SBUS_CH_RIGHT_X] = input.rc.rocker_r_,
                [RC_SBUS_CH_RIGHT_Y] = input.rc.rocker_r1,
                [RC_SBUS_CH_LEFT_X] = input.rc.rocker_l_,
                [RC_SBUS_CH_LEFT_Y] = input.rc.rocker_l1,
            };
            ApplySticks(sticks);
        }
        else if (switch_is_up(input.rc.switch_left))
        {
            // 进入 C 档重新建立许可，旧计数和按住的左键不能恢复发射。
            if (!video_keyboard_active)
            {
                keyboard_shoot_allowed = 0;
                keyboard_shoot_last_key_count = input.key_count[KEY_PRESS][Key_G];
                video_keyboard_r_count_at_entry = input.key_count[KEY_PRESS][Key_R];
                video_fold_b_count = input.key_count[KEY_PRESS][Key_B];
                video_fold_x_count = input.key_count[KEY_PRESS][Key_X];
                video_keyboard_active = 1;
            }

            // B 收起，X 展开。只响应进入 C 档后的新按键。
            const uint8_t b_count = input.key_count[KEY_PRESS][Key_B];
            const uint8_t x_count = input.key_count[KEY_PRESS][Key_X];
            if (x_count != video_fold_x_count)
                video_fold_requested = 0;
            else if (b_count != video_fold_b_count)
                video_fold_requested = 1;
            video_fold_b_count = b_count;
            video_fold_x_count = x_count;

            // 折叠或展开过渡中忽略小陀螺切换，展开后从平移恢复。
            if (video_fold_requested || gimbal_fetch_data.fold_state)
                video_keyboard_r_count_at_entry = input.key_count[KEY_PRESS][Key_R];
            MouseKeySet(&input);
        }
        else if (switch_is_mid(input.rc.switch_left))
            vision_requested = 1;

        // 发射许可仅在 C 档有效，离开 C 档立即撤销。
        if (!switch_is_up(input.rc.switch_left))
        {
            video_keyboard_active = 0;
            keyboard_shoot_allowed = 0;
            shoot_cmd_send = (Shoot_Ctrl_Cmd_s){.shoot_mode = SHOOT_OFF,
                .friction_mode = FRICTION_OFF, .load_mode = LOAD_STOP};
            keyboard_shoot_fire_active = 0;
        }

        // 切出键盘档仍保持收起请求，返回 C 档按 X 才展开。
        if (video_fold_requested)
            gimbal_cmd_send.gimbal_mode = GIMBAL_FOLD_MODE;
#else
        if (input.rc.sw[RC_SBUS_SW_SWA] == -1)
        {
            vision_requested = RemoteControlSet(&input);
        }
        else if (switch_is_up(input.rc.switch_left))
            MouseKeySet(&input);
        else if (switch_is_mid(input.rc.switch_left))
        {
            gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
            vision_requested = 1;
        }
#endif
    }
    UpdateVisionControl(vision_requested, was_gyro);
    if (!stopped)
    {
        // 自动抬头期间同步清零遥控目标，结束后从水平恢复手动。
        if (gimbal_fetch_data.pitch_deploying)
        {
            gimbal_cmd_send.pitch = 0.0f;
            gimbal_cmd_send.pitch_vel = gimbal_cmd_send.pitch_acc = 0.0f;
        }
        gimbal_cmd_send.pitch = LimitPitchTarget(gimbal_cmd_send.pitch);
        if (gimbal_cmd_send.gimbal_mode == GIMBAL_FOLD_MODE || gimbal_fetch_data.fold_state)
        {
            // 使用当前航向恢复遥控。折叠期间保留摇杆平移和云台坐标系。
            gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
            chassis_cmd_send.chassis_mode = CHASSIS_FOLD_TRANSLATE;
            chassis_cmd_send.offset_angle = last_gimbal_offset_deg;
            if (!gimbal_offset_valid)
                chassis_cmd_send.vx = chassis_cmd_send.vy = 0.0f;
        }
    }

    if (robot_state != ROBOT_READY || chassis_cmd_send.chassis_mode == CHASSIS_ZERO_FORCE)
        chassis_cmd_send.cap_discharge = 0U;

    // VarScope 桥接: 实测接收频率(无条件刷新, 与左开关档位无关, 便于任意模式下观测链路)
    dbg_vision_rx_freq_hz = sp_rx_freq_hz;
    dbg_vision_rx_dt_ms = sp_rx_dt_ms;
    dbg_vision_rx_dt_max_ms = sp_rx_dt_max_ms;
    // 弹速上报: 裁判系统已反馈真实弹速(>0.5 m/s)时上报真实值, 否则维持占位 15
    if (dbg_bullet_speed > 0.5f)
        SPProtocolSetBullet(dbg_bullet_speed, 0);
    else
        SPProtocolSetBullet(15.0f, 0);

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
