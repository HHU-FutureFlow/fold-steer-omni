
#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "can_comm.h"
#include "dmmotor.h"
#include "fold_calibration.h"
#include "friction_comp.h"

float debug_yaw_ref=0.0f;
float debug_yaw_now=0.0f;

static float yaw_speed_ff = 0.0f;// yaw速度前馈(deg/s,视觉下发)
static float yaw_output_ff = 0.0f;   // yaw输出前馈(加速度前馈换算电流)
volatile float yaw_speed_ff_gain =1.0f;// yaw速度前馈增益(与 pitch 同款)
volatile float yaw_acc_ff_gain =0.03f;// yaw加速度前馈增益, N·m/(rad/s²); 台架旧deg链路0.0005236等效

/* Yaw 双环参数，主代码默认为台架最后确认值，可在线微调。 */
volatile float yaw_angle_kp = 10.0f;
volatile float yaw_angle_ki = 0.0f;
volatile float yaw_angle_kd = 0.0f;
volatile float yaw_angle_i_limit = 100.0f;
volatile float yaw_angle_out_limit = 500.0f;
volatile float yaw_speed_kp = 0.07f;
volatile float yaw_speed_ki = 0.008f;
volatile float yaw_speed_kd = 0.0f;
volatile float yaw_speed_i_limit = 2.0f;
volatile float yaw_speed_out_limit = 2.5f;

/* Yaw 摩擦/换向前馈参数。台架高频目标下摩擦/换向补偿会放大脉冲，正式版关闭。 */
volatile float yaw_friction_nm = 0.08f;
volatile float yaw_friction_viscous_nm_per_dps = 0.0f;
volatile float yaw_reverse_extra_nm = 0.0f;
volatile float yaw_reverse_time_ms = 50.0f;
volatile float yaw_friction_deadband_dps = 0.3f;

static FrictionCompState yaw_comp_state;
static float yaw_gyro_deg;
static float motor_angle=0.0f;

static DMMotorInstance *yaw_motor;
static CANCommInstance *yaw_can_comm;

static Yaw_Ctrl_Cmd_s yaw_cmd_recv;
static Yaw_Upload_Data_s yaw_feedback_send;
static FoldYawTracker fold_yaw;
static FoldYawDwell fold_dwell;
static uint16_t park_id;
static float park_target;
static uint8_t park_lost;
volatile float debug_fold_yaw_continuous_rad;
volatile float debug_fold_yaw_target_rad;
volatile float debug_fold_yaw_error_rad;

volatile uint8_t debug_fold_yaw_parked;


static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
float yaw_rpm; // 云台yaw电机转速,单位rpm

static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{   
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x03,
            .rx_id = 0x02,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = yaw_angle_kp,
                .Ki = yaw_angle_ki,
                .Kd = yaw_angle_kd,
                .DeadBand = 0.0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                           PID_Derivative_On_Measurement | PID_DerivativeFilter,
                .IntegralLimit = yaw_angle_i_limit,

                .MaxOut = yaw_angle_out_limit,
                .Derivative_LPF_RC = 0.00f,
            },
            .speed_PID = {
                .Kp = yaw_speed_kp,
                .Ki = yaw_speed_ki,
                .Kd = yaw_speed_kd,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                           PID_Derivative_On_Measurement | PID_DerivativeFilter,
                .IntegralLimit = yaw_speed_i_limit,
                .MaxOut = yaw_speed_out_limit,
                .Derivative_LPF_RC = 0.00f,
            },
            .other_angle_feedback_ptr = &yaw_cmd_recv.yaw_angle,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &yaw_gyro_deg,
            .speed_feedforward_ptr = &yaw_speed_ff,
            .current_feedforward_ptr = &yaw_output_ff,

        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
            
        },
       
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动

    yaw_motor = DMMotorInit(&yaw_config);
    yaw_motor->motor_daemon->temp_count = 0; // 首次收到电机反馈后才标记在线
    FrictionCompReset(&yaw_comp_state);

    CANComm_Init_Config_s yaw_comm_config = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x351,
            .rx_id = 0x350,
        },
        .send_data_len = sizeof(Yaw_Upload_Data_s),
        .recv_data_len = sizeof(Yaw_Ctrl_Cmd_s),
        .daemon_count = 10,
    };

    yaw_can_comm = CANCommInit(&yaw_comm_config);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

static void ResetYawPid(void)
{
    yaw_motor->angle_PID.Pout = 0.0f;
    yaw_motor->angle_PID.Iout = 0.0f;
    yaw_motor->angle_PID.Dout = 0.0f;
    yaw_motor->angle_PID.ITerm = 0.0f;
    yaw_motor->angle_PID.Output = 0.0f;
    yaw_motor->angle_PID.Last_Output = 0.0f;
    yaw_motor->angle_PID.Last_ITerm = 0.0f;
    yaw_motor->angle_PID.Last_Dout = 0.0f;
    yaw_motor->angle_PID.Last_Err = 0.0f;
    yaw_motor->angle_PID.Ref = 0.0f;
    yaw_motor->angle_PID.Last_Measure = yaw_motor->angle_PID.Measure;

    yaw_motor->speed_PID.Pout = 0.0f;
    yaw_motor->speed_PID.Iout = 0.0f;
    yaw_motor->speed_PID.Dout = 0.0f;
    yaw_motor->speed_PID.ITerm = 0.0f;
    yaw_motor->speed_PID.Output = 0.0f;
    yaw_motor->speed_PID.Last_Output = 0.0f;
    yaw_motor->speed_PID.Last_ITerm = 0.0f;
    yaw_motor->speed_PID.Last_Dout = 0.0f;
    yaw_motor->speed_PID.Last_Err = 0.0f;
    yaw_motor->speed_PID.Ref = 0.0f;
    yaw_motor->speed_PID.Last_Measure = yaw_motor->speed_PID.Measure;
}

static void ApplyYawPidParams(void)
{
    yaw_motor->angle_PID.Kp = yaw_angle_kp;
    yaw_motor->angle_PID.Ki = yaw_angle_ki;
    yaw_motor->angle_PID.Kd = yaw_angle_kd;
    yaw_motor->angle_PID.IntegralLimit = yaw_angle_i_limit;
    yaw_motor->angle_PID.MaxOut = yaw_angle_out_limit;
    yaw_motor->speed_PID.Kp = yaw_speed_kp;
    yaw_motor->speed_PID.Ki = yaw_speed_ki;
    yaw_motor->speed_PID.Kd = yaw_speed_kd;
    yaw_motor->speed_PID.IntegralLimit = yaw_speed_i_limit;
    yaw_motor->speed_PID.MaxOut = yaw_speed_out_limit;
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    ApplyYawPidParams();
    const uint32_t now = HAL_GetTick();
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    const uint8_t comm_online = yaw_can_comm->rx_seq &&
        now - yaw_can_comm->rx_ms < 30U && CANCommIsOnline(yaw_can_comm);
    if (comm_online)
        yaw_cmd_recv = *(Yaw_Ctrl_Cmd_s *)CANCommGet(yaw_can_comm);
    const uint8_t motor_online = DaemonIsOnline(yaw_motor->motor_daemon);
    motor_angle = yaw_motor->measure.position;
    const float motor_rate = yaw_motor->measure.velocity;
    __set_PRIMASK(irq_mask);

    const int tracked = FoldTrackYaw(&fold_yaw, now, motor_online, motor_angle,
                                     DM_P_MAX - DM_P_MIN);
    yaw_feedback_send.yaw_motor_single_round_angle = motor_angle * RAD_2_DEGREE;
    yaw_feedback_send.yaw_angle = yaw_cmd_recv.yaw_angle;
    yaw_feedback_send.yaw_speed = motor_rate;
    yaw_feedback_send.online = comm_online && motor_online && tracked;
    yaw_feedback_send.parked = 0;
    yaw_feedback_send.request_id = 0;
    debug_fold_yaw_continuous_rad = tracked ? fold_yaw.continuous : NAN;
    debug_fold_yaw_target_rad = NAN;
    debug_fold_yaw_error_rad = NAN;
    yaw_gyro_deg = yaw_cmd_recv.yaw_gyro * RAD_2_DEGREE;

    if (!tracked && park_id)
        park_lost = 1;
    if (comm_online && (!yaw_cmd_recv.park || !yaw_cmd_recv.enable))
    {
        park_id = 0;
        park_lost = 0;
    }

    if (!yaw_feedback_send.online || !yaw_cmd_recv.enable ||
        yaw_cmd_recv.mode == GIMBAL_ZERO_FORCE || !isfinite(yaw_cmd_recv.yaw_angle) ||
        !isfinite(yaw_gyro_deg) || !isfinite(motor_rate))
    {
        fold_dwell.id = 0;
        ResetYawPid();
        FrictionCompReset(&yaw_comp_state);
        DMMotorStop(yaw_motor);
    }
    else if (yaw_cmd_recv.park && yaw_cmd_recv.request_id)
    {
        if (park_id != yaw_cmd_recv.request_id ||
            (park_lost && yaw_cmd_recv.park == FOLD_PARK_ALIGN))
        {
            park_id = yaw_cmd_recv.request_id;
            park_target = FoldNearestYaw(fold_yaw.continuous);
            park_lost = 0;
            fold_dwell.id = 0;
        }

        const float error = park_target - fold_yaw.continuous;
        const int allowed = !park_lost && (yaw_cmd_recv.park == FOLD_PARK_ALIGN ||
            fabsf(error) <= FOLD_YAW_TOL_RAD);
        debug_fold_yaw_target_rad = park_target;
        debug_fold_yaw_error_rad = error;

        // 保留原有速度环及限矩，停靠时用电机相对角速度反馈。
        const float kp = yaw_motor->angle_PID.Kp;
        const float speed = allowed ? fmaxf(-270.0f, fminf(270.0f, kp * error * RAD_2_DEGREE)) : 0.0f;
        yaw_gyro_deg = motor_rate * RAD_2_DEGREE;
        yaw_speed_ff = yaw_output_ff = 0.0f;
        FrictionCompReset(&yaw_comp_state);
        DMMotorSetRef(yaw_motor, yaw_cmd_recv.yaw_angle + speed / kp);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, yaw_motor);
        DMMotorEnable(yaw_motor);
        yaw_feedback_send.parked = FoldYawArrived(&fold_dwell, now, park_id, allowed, error, motor_rate);
        yaw_feedback_send.request_id = park_id;
    }
    else
    {
        fold_dwell.id = 0;
        yaw_speed_ff = yaw_speed_ff_gain * yaw_cmd_recv.yaw_vel;
        const FrictionCompParams comp_params = {
            .friction_nm = yaw_friction_nm,
            .friction_viscous_nm_per_dps = yaw_friction_viscous_nm_per_dps,
            .reverse_extra_nm = yaw_reverse_extra_nm,
            .reverse_time_s = yaw_reverse_time_ms * 0.001f,
            .deadband_dps = yaw_friction_deadband_dps,
        };
        FrictionCompOutput comp_output;
        (void)FrictionCompUpdate(&yaw_comp_state, &comp_params,
                                 yaw_motor->speed_PID.Ref, 0.005f, &comp_output);
        yaw_output_ff = yaw_acc_ff_gain * yaw_cmd_recv.yaw_acc +
                        comp_output.friction_nm + comp_output.reverse_nm;
        DMMotorSetRef(yaw_motor, yaw_cmd_recv.yaw_ref);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, yaw_motor);
        DMMotorEnable(yaw_motor);
    }

    debug_fold_yaw_parked = yaw_feedback_send.parked;
    debug_yaw_ref = yaw_motor->pid_ref;
    debug_yaw_now = yaw_cmd_recv.yaw_angle;
    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
}

#ifdef BENCH_YAW
/* 台架入口复用正式版的 Yaw 电机和云台 IMU 接收通道。 */
DMMotorInstance *GimbalBenchMotor(void)
{
    return yaw_motor;
}

CANCommInstance *GimbalBenchComm(void)
{
    return yaw_can_comm;
}
#endif
