#include "shoot.h"
#include "robot_def.h"
#include "dmmotor.h"
#include "can_comm.h"
#include "general_def.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

// DM4310 直接反馈输出轴角度（rad）和角速度（rad/s），无需按 M3508 的减速比换算。
static CANCommInstance *bus;
static DMMotorInstance *loader;
Shoot_Gate_s shoot_gate;
static loader_mode_e previous;
static float reference;
static uint8_t indexing;
static uint32_t started;

void ShootInit(void)
{
    // Motor_Init_Config_s cfg = {
    //     .can_init_config={.can_handle=&hcan2, .tx_id=0x002, .rx_id=0x012, .id_type=CAN_ID_STD},
    //     .controller_param_init_config={
    //         .angle_PID={.Kp=5, .MaxOut=3},
    //         .speed_PID={.Kp=0.5f, .MaxOut=1, .Ki=0.1f, .IntegralLimit=0.3f, .Improve=PID_Integral_Limit},
    //     },
    //     .controller_setting_init_config={
    //         .angle_feedback_source=MOTOR_FEED, .speed_feedback_source=MOTOR_FEED,
    //         .outer_loop_type=SPEED_LOOP, .close_loop_type=ANGLE_LOOP | SPEED_LOOP,
    //     },
    // };
    // loader=DMMotorInit(&cfg);
    // if (loader) DMMotorLimits(loader, 1, 0, 0);
    // CANComm_Init_Config_s comm={
    //     .can_config={.can_handle=&hcan1, .tx_id=0x313, .rx_id=0x314},
    //     .recv_data_len=sizeof(Shoot_Ctrl_Cmd_s), .send_data_len=sizeof(Shoot_Upload_Data_s),
    //     .daemon_count=4,
    // };
    // bus=CANCommInit(&comm);
}

void ShootTask(void)
{
    // if (!bus || !loader) return;
    // Shoot_Ctrl_Cmd_s cmd={0};
    // Shoot_Upload_Data_s status={0};
    // DM_Motor_Measure_s fb={0};
    // uint32_t mask=__get_PRIMASK();
    // __disable_irq();
    // uint32_t now=HAL_GetTick();
    // int fresh=bus->rx_seq && now-bus->rx_ms<30U && CANCommIsOnline(bus);
    // if (fresh) memcpy(&cmd, CANCommGet(bus), sizeof cmd);
    // __set_PRIMASK(mask);
    // int valid=DMMotorRead(loader,&fb) && !loader->fault;
    // int allow=fresh && cmd.shoot_mode==SHOOT_ON && cmd.friction_mode==FRICTION_ON &&
    //           cmd.load_mode>=LOAD_STOP && cmd.load_mode<=LOAD_BURSTFIRE &&
    //           isfinite(cmd.shoot_rate);
    // taskENTER_CRITICAL();
    // if (!allow || cmd.load_mode==LOAD_STOP)
    // {
    //     indexing=0;
    //     previous=LOAD_STOP;
    //     DMMotorDisable(loader);
    // }
    // else if (!valid || fb.state != 1)
    // {
    //     indexing=0;
    //     DMMotorProbe(loader);
    // }
    // else
    // {
    //     const float slot=6.28318531f/NUM_PER_CIRCLE;
    //     float target=0;
    //     if (cmd.load_mode!=previous)
    //     {
    //         indexing=cmd.load_mode==LOAD_1_BULLET || cmd.load_mode==LOAD_3_BULLET;
    //         started=now;
    //         reference=fb.position+slot*(cmd.load_mode==LOAD_3_BULLET ? 3 : 1);
    //     }
    //     previous=cmd.load_mode;
    //     if (indexing && (now-started>1000U || fabsf(reference-fb.position)<0.01f))
    //         indexing=0;
    //     if (indexing) target=reference;
    //     else if (cmd.load_mode==LOAD_BURSTFIRE) target=fminf(20.0f, fmaxf(0,cmd.shoot_rate*slot));
    //     else if (cmd.load_mode==LOAD_REVERSE) target=-slot;
    //     DMMotorOuterLoop(loader, indexing ? ANGLE_LOOP : SPEED_LOOP);
    //     DMMotorSetRef(loader,target);
    //     DMMotorEnable(loader);
    // }
    // taskEXIT_CRITICAL();
    // shoot_gate.can_online=fresh;
    // shoot_gate.fric_on=cmd.friction_mode==FRICTION_ON;
    // shoot_gate.loader_speed=valid ? fb.velocity*RAD_2_DEGREE : 0;
    // shoot_gate.loading=allow && cmd.load_mode!=LOAD_STOP && valid && fabsf(fb.velocity)>0.1f;
    // shoot_gate.fire_active=shoot_gate.loading;
    // if (valid)
    // {
    //     status.loader_angle=fb.position*RAD_2_DEGREE;
    //     status.loader_speed=shoot_gate.loader_speed;
    //     // 0x313 沿用原电流字段名，实际传输的是达妙电机的力矩。
    //     status.loader_current=fb.torque;
    //     status.loader_current_ref=loader->last_torque;
    // }
    // CANCommSend(bus,(uint8_t *)&status);
}
