#include "folding.h"
#include "fold_calibration.h"

float PitchEncoderTurnOffset(float raw_angle, float travel_center)
{
    // 机构行程小于半圈，展开和收起目标共用同一个编码器圈数偏移。
    return roundf((raw_angle - travel_center) / PITCH_ENCODER_PERIOD_RAD) * PITCH_ENCODER_PERIOD_RAD;
}

// 只对正向抬升加力，接近目标时线性减小，越过目标后不再推。
float PitchLiftAssist(float error_rad, float taper_rad, float max_torque)
{
    if (!(error_rad > 0.0f) || !(taper_rad > 0.0f))
        return 0.0f;
    return max_torque * fminf(error_rad / taper_rad, 1.0f);
}

bool PitchStowSettled(float error_rad, float rate_rad_s, float tolerance_rad)
{
    // error 是收起目标减去反馈。负误差超过余量表示反馈越过收起上限。
    return error_rad >= -PITCH_STOW_MARGIN_RAD &&
           fabsf(error_rad) <= tolerance_rad && fabsf(rate_rad_s) <= PITCH_SETTLED_RATE_RAD_S;
}

// 大轴经过展开区或短暂减速时仍保持小轴的机械目标。
bool PitchOpenStable(PitchDeploy *deploy, uint32_t now_ms, bool feedback_valid,
                     float open_error_rad, float rate_rad_s)
{
    const bool settled = deploy->phase == DEPLOY_OPEN_BIG && feedback_valid &&
        fabsf(open_error_rad) <= BIG_DEPLOY_FINISH_TOL_RAD &&
        fabsf(rate_rad_s) <= PITCH_SETTLED_RATE_RAD_S;
    if (!settled)
    {
        deploy->timing_open = false;
        return false;
    }
    if (!deploy->timing_open)
    {
        deploy->timing_open = true;
        deploy->stable_since_ms = now_ms;
    }
    return now_ms - deploy->stable_since_ms >= BIG_DEPLOY_STABLE_MS;
}

bool PitchDeployUpdate(PitchDeploy *deploy, bool opening, bool feedback_valid,
                       bool big_open, bool big_settled, float small_angle_rad, float big_angle_rad)
{
    if (!opening)
    {
        *deploy = (PitchDeploy){0};
        return false;
    }
    // 短时掉线时停机，恢复后继续使用同一个目标。
    if (!feedback_valid || deploy->phase == DEPLOY_FINISHED)
        return false;
    if (big_open && (deploy->phase == DEPLOY_IDLE ||
                     (deploy->phase == DEPLOY_OPEN_BIG && big_settled)))
    {
        deploy->phase = DEPLOY_FINISHED;
        return false;
    }
    if (deploy->phase == DEPLOY_IDLE)
    {
        // 同时锁存两轴起点，等待期间大轴保持该角度。
        deploy->big_hold_rad = big_angle_rad;
        deploy->small_target_rad = small_angle_rad +
            SMALL_DEPLOY_MECHANICAL_LIFT_DEG * (PITCH_ENCODER_PERIOD_RAD / 360.0f);
        deploy->small_release_rad = small_angle_rad +
            SMALL_DEPLOY_RELEASE_DEG * (PITCH_ENCODER_PERIOD_RAD / 360.0f);
        deploy->phase = DEPLOY_LIFT_SMALL;
    }
    // 实际抬升达到放行角后只切换一次，过冲也算已抬到。
    else if (deploy->phase == DEPLOY_LIFT_SMALL &&
             small_angle_rad >= deploy->small_release_rad)
        deploy->phase = DEPLOY_OPEN_BIG;
    return true;
}

bool FoldGateUpdate(FoldGate *gate, bool enabled, bool closing, bool pitch_online,
                    bool pitch_open, bool pitch_stowed, bool yaw_parked, uint16_t ack_id)
{
    if (!enabled || (!closing && pitch_open))
    {
        gate->park = FOLD_PARK_OFF;
        gate->committed = false;
        return false;
    }

    if (!closing)
    {
        // 已锁定时保持此机械角，直到展开完成。
        if (gate->park != FOLD_PARK_LOCK)
        {
            gate->committed = false;
            if (gate->park)
                gate->park = FOLD_PARK_BRAKE;
        }
        return false;
    }

    if (!pitch_online)
        return false;

    if (gate->committed)
    {
        if (pitch_stowed)
            gate->park = FOLD_PARK_LOCK;
        return true;
    }

    if (!gate->park || gate->park == FOLD_PARK_BRAKE)
    {
        if (++gate->request_id == 0)
            ++gate->request_id;
        gate->park = pitch_open ? FOLD_PARK_ALIGN : FOLD_PARK_HOLD;
        return false;
    }

    if (!yaw_parked || ack_id != gate->request_id)
        return false;

    // 只在下发收起目标前确认一次 Yaw。Pitch 自身失能仍由上游处理。
    gate->committed = true;
    gate->park = pitch_stowed ? FOLD_PARK_LOCK : FOLD_PARK_BRAKE;
    return true;
}
