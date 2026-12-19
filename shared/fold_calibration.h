#pragma once
#include <math.h>
#include <stdint.h>
// 不要用首次采样值或车头方向偏移量推算 Yaw 停靠角。
// 先将实测的 Yaw 编码器机械角（rad）填入 FOLD_YAW_RAD，再将 FOLD_YAW_VALID 设为 1，两块板须使用相同配置。
#define FOLD_YAW_VALID 0
#define FOLD_YAW_RAD NAN
#define FOLD_YAW_TOL_RAD 0.035f
#define FOLD_YAW_RATE_MAX 0.08f
#define FOLD_STABLE_MS 200U
static inline int FoldCalibrated(void)
{
    return FOLD_YAW_VALID && isfinite(FOLD_YAW_RAD) && fabsf(FOLD_YAW_RAD) <= 12.5f;
}
static inline int FoldYawOK(float pos, float rate)
{
    return FoldCalibrated() && fabsf(pos - FOLD_YAW_RAD) <= FOLD_YAW_TOL_RAD &&
           fabsf(rate) <= FOLD_YAW_RATE_MAX;
}

// 底盘板检测到反馈丢失、请求变更、角度误差超限或角速度超限时，重新开始稳定计时。
typedef struct {
    uint32_t since;
    uint16_t id;
} FoldYawDwell;

static inline int FoldYawArrived(FoldYawDwell *d, uint32_t ms, uint16_t request,
                                 int active, float pos, float rate)
{
    if (!active || !request || !FoldYawOK(pos, rate))
    {
        d->id = 0;
        return 0;
    }
    if (d->id != request)
    {
        d->since = ms;
        d->id = request;
    }
    return ms-d->since >= FOLD_STABLE_MS;
}
