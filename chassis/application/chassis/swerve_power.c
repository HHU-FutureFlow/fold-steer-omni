/**
 * @file    power_manager.c
 * @brief   底盘功率模型 + 统一比例限幅 + 舵轮预算拆分
 * @details 算法与实测参数来自 304 战队 PowerManager（MIT），针对半舵底盘做了适配：
 *          - 电机数量运行期化（2 只驱动 3508 + 2 只转向 6020）；
 *          - 限幅用"统一比例"，保证左右轮电流比不变，避免差速打滑；
 *          - 转向功率单独估算并从总预算中扣除。
 */

#include "swerve_power.h"

#include <math.h>
#include <stddef.h>

/* ============================== 模型初始化 ============================== */

void PowerMotorModelInit(PowerMotorModel_s *m,
                         float k0, float k1, float k2, float k3, float k4, float k5,
                         float conv)
{
    if (m == NULL)
        return;

    m->k0 = k0;
    m->k1 = k1;
    m->k2 = k2;
    m->k3 = k3;
    m->k4 = k4;
    m->k5 = k5;
    m->current_conversion = (conv > 1e-6f) ? conv : PM_CURRENT_CONVERSION;
}

void PowerMotorModelInitM3508(PowerMotorModel_s *m)
{
    PowerMotorModelInit(m,
                        PM_M3508_K0, PM_M3508_K1, PM_M3508_K2,
                        PM_M3508_K3, PM_M3508_K4, PM_M3508_K5,
                        PM_CURRENT_CONVERSION);
}

void PowerMotorModelInitGm6020(PowerMotorModel_s *m)
{
    PowerMotorModelInit(m,
                        PM_GM6020_K0, PM_GM6020_K1, PM_GM6020_K2,
                        PM_GM6020_K3, PM_GM6020_K4, PM_GM6020_K5,
                        PM_CURRENT_CONVERSION);
}

/* ============================== 功率预测 ============================== */

float PowerMotorPredictPower(const PowerMotorModel_s *m, float current_raw, float speed_rpm)
{
    float i, n, ai, an, p;

    if (m == NULL)
        return 0.0f;

    i = current_raw / m->current_conversion;
    n = speed_rpm;

    ai = fabsf(i);
    an = fabsf(n);

    /* 线性项与平方项取绝对值，机械项 I*N 保留符号：
     * 驱动时为正（耗电），制动时为负（回馈/少耗电）。 */
    p = m->k0 +
        m->k1 * ai +
        m->k2 * an +
        m->k3 * (i * n) +
        m->k4 * i * i +
        m->k5 * n * n;

    return p;
}

/* ============================== 统一比例限幅 ============================== */

static float DriveBusPower(const PowerMotorModel_s *model, const float *current_raw,
                           const float *speed_rpm, uint8_t count, float scale)
{
    float watts = 0.0f;
    for (uint8_t i = 0; i < count; ++i)
    {
        const float current = truncf(current_raw[i] * scale);
        watts += fmaxf(0.0f, PowerMotorPredictPower(model, current, speed_rpm[i]));
    }
    return watts;
}

float PowerCalcDriveScale(const PowerMotorModel_s *model, const float *current_raw,
                          const float *speed_rpm, uint8_t count, float budget_w)
{
    if (budget_w <= 0.0f)
        return 0.0f;
    if (DriveBusPower(model, current_raw, speed_rpm, count, 1.0f) <= budget_w)
        return 1.0f;
    if (DriveBusPower(model, current_raw, speed_rpm, count, 0.0f) > budget_w)
        return 0.0f;

    /* 即使制动功率变号，也要确保搜索区间的下界始终满足功率限制。 */
    float low = 0.0f;
    float high = 1.0f;
    for (uint8_t step = 0; step < 14; ++step)
    {
        const float mid = 0.5f * (low + high);
        if (DriveBusPower(model, current_raw, speed_rpm, count, mid) <= budget_w)
            low = mid;
        else
            high = mid;
    }
    return low;
}
