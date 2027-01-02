#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "can_comm.h"
#include <math.h>
#include "dmmotor.h"
#include "folding.h"

#define BIG_OPEN_CMD_RAD (-1.25f)
// 实机停稳后的收起上限。目标向下留余量，大 Pitch 换算到展开标定所在圈。
#define BIG_STOW_CEILING_RAD 2.62589f
#define SMALL_STOW_CEILING_RAD 1.00957f
#define BIG_STOW_RAD (BIG_STOW_CEILING_RAD - PITCH_ENCODER_PERIOD_RAD - PITCH_STOW_MARGIN_RAD)
#define SMALL_STOW_RAD (SMALL_STOW_CEILING_RAD - PITCH_STOW_MARGIN_RAD)
#define SMALL_STOW_TOL_RAD 0.04f
#define BIG_STOW_LOCK_TOL_RAD 0.08f
#define BIG_DEPLOY_KP_CODE 12U
#define BIG_DEPLOY_ASSIST_NM 0.15f
#define BIG_DEPLOY_TAPER_RAD 0.40f
#define BIG_FOLD_KP_CODE 18U
#define BIG_FOLD_KD_CODE 64U
#define SMALL_ANGLE_KP 24.0f
#define SMALL_FOLD_ANGLE_KP 5.5f
#define SMALL_SPEED_TORQUE_LIMIT 3.5f 
// 大轴放行后小轴继续追踪原目标，直到整个展开动作结束。
#define SMALL_LIFT_KP_CODE 44U
#define SMALL_LIFT_GRAVITY_MGL 1.54f
#define SMALL_LIFT_ASSIST_NM 0.20f
#define SMALL_LIFT_TAPER_RAD (2.0f * DEGREE_2_RAD)
#define SMALL_DEPLOY_KD_CODE 704U
#define SMALL_FOLD_TORQUE_LIMIT 3.0f
#define BIG_STOW_TORQUE_FF 0.87f
#define SMALL_STOW_TORQUE_FF 1.54f
#define BIG_OPEN_MEASURED_RAD (-1.15110f)
#define BIG_OPEN_TOL_RAD 0.18f


static float pitch_speed_ff = 0.0f;// pitch速度前馈
static float pitch_output_ff = 0.0f;   // pitch输出前馈(重力补偿+加速度前馈)
volatile float pitch_speed_ff_gain = 1.0f;//速度前馈增益
volatile float pitch_acc_ff_gain = 0.04f;//pitch加速度前馈增益, N·m/(rad/s²)
/* 重力前馈 τ = M·g·L·cos(Pitch+零位偏置)，单位 N·m；可在 EmberProbe 里实时微调 */
volatile float pitch_gravity_mgl = 0.40f ;// 1.115f;
static float pitch_gyro_deg;

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DMMotorInstance *small_pitch_motor,*big_pitch_motor;
static CANCommInstance *yaw_can_comm;
float ref;
//板间通信内容的缓存
static Yaw_Ctrl_Cmd_s yaw_cmd_send;
static Yaw_Upload_Data_s yaw_feedback_recv;
static float yaw_motor_single_round_angle;
static FoldGate fold_gate;
static float fold_hold_big, fold_hold_small;
static bool fold_hold_valid;
static PitchDeploy pitch_deploy;


static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static BMI088Instance *bmi088; // 云台IMU

static void SetSmallPitchTarget(DMMotorCtrlMode_e mode, float target)
{
    // 与电机任务的成对读取对应。IMU 模式用度，MIT 模式用弧度。
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    DMMotorSetRef(small_pitch_motor, target);
    DMMotorSetCtrlMode(small_pitch_motor, mode);
    __set_PRIMASK(mask);
}

static float LimitPitchAngle(float pitch_ref)
{
    if (pitch_ref > PITCH_MAX_ANGLE)
        pitch_ref = PITCH_MAX_ANGLE;
    else if (pitch_ref < PITCH_MIN_ANGLE)
        pitch_ref = PITCH_MIN_ANGLE;
    return -pitch_ref;
}



void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x012,//大pitch0x002
            .rx_id = 0x009,//0x008
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = SMALL_ANGLE_KP,
                .Ki = 0.3f,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit ,
                .IntegralLimit = 20,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 0.01f,
                .Ki = 0.01,  
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit ,
                .IntegralLimit = 2,
                .MaxOut = SMALL_SPEED_TORQUE_LIMIT,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->Pitch,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &pitch_gyro_deg,
            .speed_feedforward_ptr = &pitch_speed_ff,
            .current_feedforward_ptr = &pitch_output_ff,


        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,

        },
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
   
    small_pitch_motor = DMMotorInit(&pitch_config);

#ifndef BENCH_PITCH
    Motor_Init_Config_s big_pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x002,//大pitch0x002
            .rx_id = 0x008,//0x008
        },
    };
     big_pitch_motor = DMMotorInit(&big_pitch_config);
     big_pitch_motor->motor_daemon->temp_count = 0;
#endif
     small_pitch_motor->motor_daemon->temp_count = 0;


    CANComm_Init_Config_s yaw_comm_config = 
    {
    .can_config = 
    {
        .can_handle = &hcan1,
        .tx_id = 0x350,
        .rx_id = 0x351,
    },
    .send_data_len = sizeof(Yaw_Ctrl_Cmd_s),
    .recv_data_len = sizeof(Yaw_Upload_Data_s),
    .daemon_count = 10,
    };

    yaw_can_comm = CANCommInit(&yaw_comm_config);


    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    DMMotorSetCtrlMode(big_pitch_motor, Motor_POSITION_MODE);

    /* 小 Pitch 的 IMU.Pitch 与 Gyro[0] 同向，速度反馈直接使用 Gyro[0]。 */
    pitch_gyro_deg = gimba_IMU_data->Gyro[0] * RAD_2_DEGREE;

    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    
    gimbal_cmd_recv.pitch = LimitPitchAngle(gimbal_cmd_recv.pitch);

    const uint32_t now = HAL_GetTick();
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    const bool yaw_link = yaw_can_comm->rx_seq && now - yaw_can_comm->rx_ms < 30U &&
                          CANCommIsOnline(yaw_can_comm);
    if (yaw_link)
        yaw_feedback_recv = *(Yaw_Upload_Data_s *)CANCommGet(yaw_can_comm);
    const float big_angle = big_pitch_motor->measure.position;
    const float big_rate = big_pitch_motor->measure.velocity;
    const float small_angle = small_pitch_motor->measure.position;
    const float small_rate = small_pitch_motor->measure.velocity;
    const bool pitch_motors_online = DaemonIsOnline(big_pitch_motor->motor_daemon) &&
                                     DaemonIsOnline(small_pitch_motor->motor_daemon);
    __set_PRIMASK(irq_mask);

    const bool yaw_online = yaw_link && yaw_feedback_recv.online &&
                            isfinite(yaw_feedback_recv.yaw_motor_single_round_angle);
    if (yaw_online)
        yaw_motor_single_round_angle = yaw_feedback_recv.yaw_motor_single_round_angle;
    const bool closing = gimbal_cmd_recv.gimbal_mode == GIMBAL_FOLD_MODE;
    const float imu_pitch = gimba_IMU_data->Pitch;
    const bool pitch_online = pitch_motors_online && isfinite(big_angle) && isfinite(big_rate) &&
                              isfinite(small_angle) && isfinite(small_rate) && isfinite(imu_pitch);
    const float big_turn_offset = pitch_online ?
        PitchEncoderTurnOffset(big_angle, (BIG_OPEN_MEASURED_RAD + BIG_STOW_RAD) * 0.5f) : 0.0f;
    const float big_open_ref = BIG_OPEN_CMD_RAD + big_turn_offset;
    const float big_stow_ref = BIG_STOW_RAD + big_turn_offset;
    const float big_stow_error = big_stow_ref - big_angle;
    const float small_stow_error = remainderf(SMALL_STOW_RAD - small_angle, PITCH_ENCODER_PERIOD_RAD);
    const float big_open_error = big_angle - (BIG_OPEN_MEASURED_RAD + big_turn_offset);
    const bool pitch_open = pitch_online && fabsf(big_open_error) <= BIG_OPEN_TOL_RAD;
    const bool big_open_stable = PitchOpenStable(&pitch_deploy, now, pitch_online,
                                                big_open_error, big_rate);
    const bool pitch_avoiding = PitchDeployUpdate(&pitch_deploy,
        gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE, pitch_online, pitch_open,
        big_open_stable, small_angle, big_angle);
    const bool waiting_for_small = pitch_avoiding && pitch_deploy.phase == DEPLOY_LIFT_SMALL;

    const bool big_stowed = PitchStowSettled(big_stow_error, big_rate, BIG_STOW_LOCK_TOL_RAD);
    const bool small_stowed = PitchStowSettled(small_stow_error, small_rate, SMALL_STOW_TOL_RAD);
    const bool pitch_stowed = pitch_online && big_stowed && small_stowed;
    const bool fold_pitch = FoldGateUpdate(&fold_gate, gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE,
        closing, pitch_online, pitch_open && !pitch_avoiding, pitch_stowed,
        yaw_online && yaw_feedback_recv.parked, yaw_feedback_recv.request_id);

    if (!closing || fold_pitch || !pitch_online)
        fold_hold_valid = false;
    else if (!fold_hold_valid)
    {
        fold_hold_big = big_angle;
        fold_hold_small = -imu_pitch;
        fold_hold_valid = true;
    }

    /* 小 Pitch 前馈：速度前馈加在速度环参考(deg/s)；力矩前馈=重力补偿+加速度前馈 */
    const bool pitch_auto = closing || pitch_avoiding;
    pitch_speed_ff = pitch_auto ? 0.0f : pitch_speed_ff_gain * gimbal_cmd_recv.pitch_vel;
    const float pitch_rad = (imu_pitch + PITCH_LEVEL_OFFSET_DEG) * DEGREE_2_RAD;
    const bool at_stow = fold_pitch && fabsf(big_stow_error) <= BIG_OPEN_TOL_RAD;
    const bool big_folding = fold_pitch && !big_stowed;
    const bool small_folding = fold_pitch && (!at_stow || !small_stowed);
    const bool big_deploying = pitch_avoiding && !waiting_for_small && !pitch_open;

    // 收起时加力和加阻尼。各轴进入收起窗口后退回保持参数。
    small_pitch_motor->angle_PID.Kp = small_folding ? SMALL_FOLD_ANGLE_KP : SMALL_ANGLE_KP;
    small_pitch_motor->speed_PID.MaxOut = small_folding ? SMALL_FOLD_TORQUE_LIMIT : SMALL_SPEED_TORQUE_LIMIT;
    const uint16_t big_kp = big_folding ? BIG_FOLD_KP_CODE :
        big_deploying ? BIG_DEPLOY_KP_CODE : DM_POSITION_KP_DEFAULT;
    float big_ff = (fold_pitch || waiting_for_small) ? BIG_STOW_TORQUE_FF : DM_POSITION_TORQUE_FF_DEFAULT;
    if (big_deploying)
        big_ff += PitchLiftAssist(big_open_ref - big_angle, BIG_DEPLOY_TAPER_RAD, BIG_DEPLOY_ASSIST_NM);
    DMMotorSetPositionEffort(big_pitch_motor, big_kp,
        big_folding ? BIG_FOLD_KD_CODE : DM_POSITION_KD_DEFAULT, big_ff);
    const float gravity_mgl = pitch_avoiding ? SMALL_LIFT_GRAVITY_MGL : pitch_gravity_mgl;
    pitch_output_ff = at_stow ? SMALL_STOW_TORQUE_FF : gravity_mgl * cosf(pitch_rad);
    if (!pitch_auto)
        pitch_output_ff += pitch_acc_ff_gain * gimbal_cmd_recv.pitch_acc;

    const bool yaw_locked = closing || fold_gate.park;
    yaw_cmd_send.yaw_ref = yaw_locked ? gimba_IMU_data->YawTotalAngle : gimbal_cmd_recv.yaw;
    yaw_cmd_send.park = pitch_online || !closing ? fold_gate.park : 0;
    yaw_cmd_send.request_id = fold_gate.request_id;
    yaw_cmd_send.yaw_angle = gimba_IMU_data->YawTotalAngle;
    yaw_cmd_send.yaw_gyro = gimba_IMU_data->Gyro[2];
    yaw_cmd_send.mode = (uint8_t)gimbal_cmd_recv.gimbal_mode;
    yaw_cmd_send.enable = gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE && (!closing || pitch_online);
    yaw_cmd_send.yaw_vel = yaw_locked ? 0.0f : gimbal_cmd_recv.yaw_vel;
    yaw_cmd_send.yaw_acc = yaw_locked ? 0.0f : gimbal_cmd_recv.yaw_acc;

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DMMotorStop(small_pitch_motor);
        DMMotorStop(big_pitch_motor);
        break;
    // 使用陀螺仪的反馈，视觉模式采用
    case GIMBAL_GYRO_MODE:
        if (!pitch_online)
        {
            DMMotorStop(small_pitch_motor);
            DMMotorStop(big_pitch_motor);
            break;
        }
        DMMotorSetRef(big_pitch_motor, waiting_for_small ? pitch_deploy.big_hold_rad : big_open_ref);
        DMMotorEnable(big_pitch_motor);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, big_pitch_motor);
        if (pitch_avoiding)
        {
            // IMU 仅用于重力前馈，MIT 位置目标使用起步机械角和避让偏移。
            const float small_ff = pitch_output_ff +
                PitchLiftAssist(pitch_deploy.small_target_rad - small_angle,
                                SMALL_LIFT_TAPER_RAD, SMALL_LIFT_ASSIST_NM);
            DMMotorSetPositionEffort(small_pitch_motor, SMALL_LIFT_KP_CODE,
                                     SMALL_DEPLOY_KD_CODE, small_ff);
            SetSmallPitchTarget(Motor_POSITION_MODE, pitch_deploy.small_target_rad);
        }
        else
        {
            SetSmallPitchTarget(IMU_POSITION_MODE, gimbal_cmd_recv.pitch);
        }
        DMMotorEnable(small_pitch_motor);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, small_pitch_motor);
        break;
    
    case GIMBAL_FOLD_MODE:
    {
        if (!pitch_online)
        {
            DMMotorStop(small_pitch_motor);
            DMMotorStop(big_pitch_motor);
            break;
        }
        DMMotorSetMode(DM_CMD_MOTOR_MODE, big_pitch_motor);
        DMMotorEnable(big_pitch_motor);
        // 收起行程保持原 IMU 水平控制。大轴进入收起区后，小轴用实测编码器误差修正 IMU 目标。
        float small_ref = fold_pitch ? 0.0f : fold_hold_small;
        if (at_stow)
            small_ref = -(imu_pitch + small_stow_error * RAD_2_DEGREE);
        SetSmallPitchTarget(IMU_POSITION_MODE, small_ref);
        DMMotorEnable(small_pitch_motor);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, small_pitch_motor);
        DMMotorSetRef(big_pitch_motor, fold_pitch ? big_stow_ref : fold_hold_big);
        break;
    }
    default:
        break;
    }


    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_cmd_send);

    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...


    gimbal_feedback_data.yaw_online = yaw_online;
    gimbal_feedback_data.fold_state = yaw_locked;
    gimbal_feedback_data.pitch_deploying = pitch_avoiding;


    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor_single_round_angle;
    
    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    ref = -gimbal_cmd_recv.pitch;

   
}

#ifdef BENCH_PITCH
/* 台架入口复用正式版的 IMU、小 Pitch 电机和板间发送配置。 */
DMMotorInstance *GimbalBenchMotor(void)
{
    return small_pitch_motor;
}

attitude_t *GimbalBenchImu(void)
{
    return gimba_IMU_data;
}

CANCommInstance *GimbalBenchComm(void)
{
    return yaw_can_comm;
}
#endif

