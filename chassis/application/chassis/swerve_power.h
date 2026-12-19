/**
 * 半舵轮功率估算。保留原舵轮项目的 304 战队 PowerManager 模型 (MIT)。
 * I 为原始电流值 / 1000，N 为转子转速 rpm。
 * P = k0 + k1 |I| + k2 |N| + k3 I N + k4 I² + k5 N²。
 * 裁判系统与电容预算由框架的 modules/motor/power_manager 提供。
 */
#pragma once
#include <stdint.h>

#define PM_CHASSIS_POWER_LIMIT_W 100.0f
#define SWERVE_MARGIN            0.02f
#define PM_STEER_POWER_RESERVE   5.0f
#define PM_STEER_POWER_SCALE     1.15f

#define PM_M3508_K0                 0.65213f
#define PM_M3508_K1                (-0.15659f)
#define PM_M3508_K2                 0.00041660f
#define PM_M3508_K3                 0.00235415f
#define PM_M3508_K4                 0.20022f
#define PM_M3508_K5                 1.08e-7f

#define PM_GM6020_K0                0.7507578f
#define PM_GM6020_K1               (-0.0759636f)
#define PM_GM6020_K2               (-0.00153397f)
#define PM_GM6020_K3                0.01225624f
#define PM_GM6020_K4                0.19101805f
#define PM_GM6020_K5                0.0000066450f

/** 反馈原始电流 → 模型输入电流 的换算系数（与原版 real_current_conversion 一致） */
#define PM_CURRENT_CONVERSION       1000.0f

/* ============================== 数据结构 ============================== */

/** 单电机功率模型参数 */
typedef struct
{
    float k0, k1, k2, k3, k4, k5; /**< 拟合系数，见文件头公式 */
    float current_conversion;     /**< 反馈原始电流 → 模型输入（用 PM_CURRENT_CONVERSION） */
} PowerMotorModel_s;

/* ================================ 接口 ================================ */

/**
 * @brief 通用初始化
 * @param conv 反馈电流换算系数，填 PM_CURRENT_CONVERSION 即可
 */
void PowerMotorModelInit(PowerMotorModel_s *m,
                         float k0, float k1, float k2, float k3, float k4, float k5,
                         float conv);

/** @brief 用 304 实测的 M3508 参数初始化（驱动轮 3508 用这个） */
void PowerMotorModelInitM3508(PowerMotorModel_s *m);

/** @brief 用 304 实测的 GM6020 参数初始化（转向 6020 用这个，只做功率估算） */
void PowerMotorModelInitGm6020(PowerMotorModel_s *m);

/**
 * @brief 预测单个电机在该电流/转速下的输入功率(W)
 *
 * @param current_raw 电流原始值（PID 即将下发的值，或反馈值），±16384 量纲
 * @param speed_rpm   **转子**转速，单位 rpm，带符号
 * @return 预测功率(W)；制动工况(I 与 N 反号)时机械项为负，可能返回负值
 *
 * @note 线性项、平方项都用绝对值（与拟合时一致），只有 I*N 保留符号，
 *       这样"刹车/发电"时不会被误算成耗电。
 */
float PowerMotorPredictPower(const PowerMotorModel_s *m, float current_raw, float speed_rpm);
float PowerCalcDriveScale(const PowerMotorModel_s *model, const float *current_raw,
                          const float *speed_rpm, uint8_t count, float budget_w);
