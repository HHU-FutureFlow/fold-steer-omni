
#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "can_comm.h"
#include "dmmotor.h"

float debug_yaw_ref=0.0f;
float debug_yaw_now=0.0f;

static float yaw_speed_ff = 0.0f;// yaw速度前馈(deg/s,视觉下发)
static float yaw_output_ff = 0.0f;   // yaw输出前馈(加速度前馈换算电流)
volatile float yaw_speed_ff_gain =1.0f;// yaw速度前馈增益(先PID, 高频再补前馈)
volatile float yaw_acc_ff_gain =0.06f;// yaw加速度前馈增益(峰值超调回退)
static float yaw_gyro_deg;
static float motor_angle=0.0f;

static DMMotorInstance *yaw_motor;
static CANCommInstance *yaw_can_comm;

static Yaw_Ctrl_Cmd_s yaw_cmd_recv;
static Yaw_Upload_Data_s yaw_feedback_send;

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
            .tx_id = 0x003,
            .rx_id = 0x002,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 7.0f,
                .Ki = 0.05f,
                .Kd = 0,
                .DeadBand = 0.0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                .IntegralLimit = 20,

                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 0.03f,
                .Ki = 0.0f, 
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                .IntegralLimit = 2,
                .MaxOut = 3.5, // Yaw 软件限矩 2.5 N·m(高频跟踪调参)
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

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    

    if (!CANCommIsOnline(yaw_can_comm))
    {
        DMMotorStop(yaw_motor);

        
        yaw_feedback_send.yaw_angle = yaw_cmd_recv.yaw_angle;
        yaw_feedback_send.online = 0;

        CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);
        return;
    }
   

    yaw_cmd_recv = *(Yaw_Ctrl_Cmd_s *)CANCommGet(yaw_can_comm);
    yaw_gyro_deg = yaw_cmd_recv.yaw_gyro * RAD_2_DEGREE;

    /* 视觉绝对 yaw 目标在 [-180,180] 内周期回绕，而 YawTotalAngle 是连续累计角。
     * 若直接把回绕后的目标与连续反馈相减，±180° 处会产生 360° 跳变，P 会驱动
     * Yaw 多转整圈（套圈）。这里把目标平移到离当前连续角最近的等价角。 */
    float yaw_ref_unwrapped = yaw_cmd_recv.yaw_ref;
    const float yaw_angle_now = yaw_cmd_recv.yaw_angle;
    while (yaw_ref_unwrapped - yaw_angle_now > 180.0f)
        yaw_ref_unwrapped -= 360.0f;
    while (yaw_ref_unwrapped - yaw_angle_now < -180.0f)
        yaw_ref_unwrapped += 360.0f;

    if ( !yaw_cmd_recv.enable || yaw_cmd_recv.mode == GIMBAL_ZERO_FORCE )
    {
        DMMotorStop(yaw_motor);
    }
    else
    {
        yaw_speed_ff = yaw_speed_ff_gain * yaw_cmd_recv.yaw_vel;
        yaw_output_ff = yaw_acc_ff_gain * yaw_cmd_recv.yaw_acc;
        DMMotorEnable(yaw_motor);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, yaw_motor);
        DMMotorSetRef(yaw_motor, yaw_ref_unwrapped);
    }

    motor_angle = yaw_motor->measure.position;
    yaw_feedback_send.yaw_motor_single_round_angle = motor_angle * RAD_2_DEGREE;
    yaw_feedback_send.yaw_angle = yaw_cmd_recv.yaw_angle;
    yaw_feedback_send.online = DaemonIsOnline(yaw_motor->motor_daemon);

    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_feedback_send);


        
    debug_yaw_ref=yaw_ref_unwrapped;
    debug_yaw_now=yaw_cmd_recv.yaw_angle;
    
    
}

















