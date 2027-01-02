#pragma once

#include <math.h>
#include <stdint.h>

/* 单轴换向/摩擦补偿状态。方向只跟随目标速度，避免用测量速度在零速附近反复翻转。 */
typedef struct
{
    int8_t last_dir;
    float reverse_left_s;
} FrictionCompState;

typedef struct
{
    float friction_nm;
    float friction_viscous_nm_per_dps;
    float reverse_extra_nm;
    float reverse_time_s;
    float deadband_dps;
} FrictionCompParams;

typedef struct
{
    float friction_nm;
    float reverse_nm;
} FrictionCompOutput;

static inline void FrictionCompReset(FrictionCompState *state)
{
    if (state == 0)
        return;
    state->last_dir = 0;
    state->reverse_left_s = 0.0f;
}

static inline float FrictionCompUpdate(FrictionCompState *state, const FrictionCompParams *params,
                                       float speed_ref_dps, float dt_s, FrictionCompOutput *out)
{
    if (out != 0)
    {
        out->friction_nm = 0.0f;
        out->reverse_nm = 0.0f;
    }
    if (state == 0 || params == 0)
        return 0.0f;

    /* 补偿量全部为 0 时完全不参与控制，复位方向记忆。 */
    if (params->friction_nm == 0.0f && params->friction_viscous_nm_per_dps == 0.0f &&
        params->reverse_extra_nm == 0.0f)
    {
        FrictionCompReset(state);
        return 0.0f;
    }

    const float deadband = fabsf(params->deadband_dps);
    int8_t dir = 0;
    if (speed_ref_dps > deadband)
        dir = 1;
    else if (speed_ref_dps < -deadband)
        dir = -1;

    if (dir != 0)
    {
        if (state->last_dir != 0 && dir != state->last_dir)
            state->reverse_left_s = fmaxf(0.0f, params->reverse_time_s);
        state->last_dir = dir;
    }

    float friction = 0.0f;
    float reverse = 0.0f;
    if (dir != 0)
    {
        friction = (params->friction_nm +
                    params->friction_viscous_nm_per_dps * fabsf(speed_ref_dps)) * (float)dir;
        if (state->reverse_left_s > 0.0f)
            reverse = params->reverse_extra_nm * (float)dir;
    }

    if (state->reverse_left_s > 0.0f)
    {
        state->reverse_left_s -= fmaxf(0.0f, dt_s);
        if (state->reverse_left_s < 0.0f)
            state->reverse_left_s = 0.0f;
    }

    if (!isfinite(friction))
        friction = 0.0f;
    if (!isfinite(reverse))
        reverse = 0.0f;
    if (out != 0)
    {
        out->friction_nm = friction;
        out->reverse_nm = reverse;
    }
    return friction + reverse;
}
