// 过洞steer-omni-ff 的 DM4340 MIT 驱动，量程须与电调配置一致。
#ifndef DM4340_H
#define DM4340_H

#include <stdint.h>
#include "bsp_can.h"

/* ---------------- MIT 物理量程 ---------------- */
#define DM4340_P_MIN (-12.5f)
#define DM4340_P_MAX (12.5f)
#define DM4340_V_MIN (-30.0f)
#define DM4340_V_MAX (30.0f)
#define DM4340_T_MIN (-28.0f)
#define DM4340_T_MAX (28.0f)

/* Kp / Kd 的编码量程(达妙规定) */
#define DM4340_KP_MAX (500.0f)
#define DM4340_KD_MAX (5.0f)

/* 使能 / 停止 命令 */
#define DM4340_CMD_ENABLE   (0xFCu)
#define DM4340_CMD_DISABLE  (0xFDu)

typedef struct
{
    CAN_HandleTypeDef *can_handle; /* &hcan1 / &hcan2 */
    uint32_t tx_id;                /* 电机 CAN ID, 例如 0x002 */
    uint32_t rx_id;                /* MASTER ID, 反馈帧, 例如 0x012 */
} DM4340_Init_Config_s;

typedef struct
{
    float position_rad;    /* 输出轴角度(减速箱后), rad */
    float velocity_rad_s;  /* 输出轴角速度, rad/s  */
    float torque_nm;       /* 输出轴力矩, N·m      */
    float t_mos;           /* MOS 温度 °C          */
    float t_rotor;         /* 线圈温度 °C          */
    uint8_t state;         /* 4bit 状态(bit0=使能,bit1=错误...) */
    uint32_t last_rx_ms;
    uint32_t rx_count;
} DM4340_Measure_s;

typedef struct
{
    DM4340_Measure_s measure;
    CANInstance *can;
} DM4340Instance;

DM4340Instance *DM4340Init(const DM4340_Init_Config_s *cfg);
void DM4340Enable(DM4340Instance *m);
void DM4340Disable(DM4340Instance *m);
void DM4340SetTorque(DM4340Instance *m, float tau_nm);

#endif
