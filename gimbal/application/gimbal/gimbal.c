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


static float pitch_speed_ff = 0.0f;// pitch速度前馈
static float pitch_output_ff = 0.0f;   // pitch输出前馈(重力补偿+加速度前馈)
volatile float pitch_speed_ff_gain = 1.0f;//速度前馈增益
volatile float pitch_acc_ff_gain = 0.03f;//pitch加速度前馈增益
/* 重力前馈 τ = M·g·L·cos(Pitch+零位偏置)，单位 N·m；可在 EmberProbe 里实时微调 */
volatile float pitch_gravity_mgl = 1.10f;
static float pitch_gyro_deg;

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DMMotorInstance *small_pitch_motor,*big_pitch_motor;
static CANCommInstance *yaw_can_comm;
float ref;
//板间通信内容的缓存
static Yaw_Ctrl_Cmd_s yaw_cmd_send;
static Yaw_Upload_Data_s yaw_feedback_recv;
static float yaw_motor_single_round_angle;


static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static BMI088Instance *bmi088; // 云台IMU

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
                .Kp = 4.0f,
                .Ki = 0.0f,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit ,
                .IntegralLimit = 5,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 0.015f,
                .Ki = 0.0,  
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit ,
                .IntegralLimit = 2,
                .MaxOut = 2,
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

    Motor_Init_Config_s big_pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 0x002,//大pitch0x002
            .rx_id = 0x008,//0x008
        },
    };
     big_pitch_motor = DMMotorInit(&big_pitch_config);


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
    DMMotorSetCtrlMode(small_pitch_motor, IMU_POSITION_MODE);
    DMMotorSetCtrlMode(big_pitch_motor, Motor_POSITION_MODE);

    pitch_gyro_deg = gimba_IMU_data->Gyro[0] * RAD_2_DEGREE;

    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    
    gimbal_cmd_recv.pitch = LimitPitchAngle(gimbal_cmd_recv.pitch);

    /* 小 Pitch 前馈：速度前馈加在速度环参考(deg/s)；力矩前馈=重力补偿+加速度前馈 */
    pitch_speed_ff = pitch_speed_ff_gain * gimbal_cmd_recv.pitch_vel;
    const float pitch_rad = (gimba_IMU_data->Pitch + PITCH_LEVEL_OFFSET_DEG) * DEGREE_2_RAD;
    pitch_output_ff = pitch_gravity_mgl * cosf(pitch_rad) + pitch_acc_ff_gain * gimbal_cmd_recv.pitch_acc;

    yaw_cmd_send.yaw_ref = gimbal_cmd_recv.yaw;
    yaw_cmd_send.yaw_angle = gimba_IMU_data->YawTotalAngle;
    yaw_cmd_send.yaw_gyro = gimba_IMU_data->Gyro[2];
    yaw_cmd_send.mode = (uint8_t)gimbal_cmd_recv.gimbal_mode;
    yaw_cmd_send.enable =gimbal_cmd_recv.gimbal_mode != GIMBAL_ZERO_FORCE;
    yaw_cmd_send.yaw_vel = gimbal_cmd_recv.yaw_vel;
    yaw_cmd_send.yaw_acc = gimbal_cmd_recv.yaw_acc;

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
        // 后续只保留此模式
        DMMotorSetMode(DM_CMD_MOTOR_MODE, big_pitch_motor);
        DMMotorEnable(big_pitch_motor);
        DMMotorSetRef(small_pitch_motor, gimbal_cmd_recv.pitch);
        DMMotorEnable(small_pitch_motor);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, small_pitch_motor);
        DMMotorSetRef(big_pitch_motor, -1.25f); // 大pitch电机打开  
        break;
    
    case GIMBAL_FOLD_MODE: 
    
        DMMotorSetMode(DM_CMD_MOTOR_MODE, big_pitch_motor);
        DMMotorEnable(big_pitch_motor);
        DMMotorSetRef(small_pitch_motor, 0.0f); 
        DMMotorEnable(small_pitch_motor);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, small_pitch_motor);
        DMMotorSetRef(big_pitch_motor, -3.66f); // 大pitch电机折叠

        break;
    default:
        break;
    }


    CANCommSend(yaw_can_comm, (uint8_t *)&yaw_cmd_send);

    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...


    gimbal_feedback_data.yaw_online = 0;
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    if (CANCommIsOnline(yaw_can_comm))
    {
        Yaw_Upload_Data_s *yaw_feedback = (Yaw_Upload_Data_s *)CANCommGet(yaw_can_comm);

        yaw_feedback_recv = *yaw_feedback;
        if (yaw_feedback_recv.online && isfinite(yaw_feedback_recv.yaw_motor_single_round_angle))
        {
            yaw_motor_single_round_angle = yaw_feedback_recv.yaw_motor_single_round_angle;
            gimbal_feedback_data.yaw_online = 1;
        }
    }
    __set_PRIMASK(irq_mask);


    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor_single_round_angle;
    
    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    ref = -gimbal_cmd_recv.pitch;

   
}

