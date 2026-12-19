// #include "folding.h"
// #include "fold_calibration.h"
// #include <math.h>

// static float advance(float x, float goal, float rate, float dt)
// {
//     float d = goal-x;
//     float step = fminf(rate, sqrtf(8.0f*fabsf(d))) * dt;
//     return x + fmaxf(-step, fminf(step, d));
// }
// static void enter(FoldState *s, FoldPhase phase, uint32_t now)
// {
//     s->phase = phase;
//     s->since = now;
//     s->timing = 0;
// }
// static int stable(FoldState *s, int ok, uint32_t now)
// {
//     if (!ok) { s->timing = 0; return 0; }
//     if (!s->timing) { s->stable_at = now; s->timing = 1; }
//     return now-s->stable_at >= FOLD_STABLE_MS;
// }
// static void hold(FoldState *s, const FoldInput *i)
// {
//     s->big_ref = i->big;
//     s->small_ref = i->small;
//     s->imu_control = 0;
//     s->hold_valid = i->pair_ready && isfinite(i->big) && isfinite(i->small) &&
//         i->big >= BIG_MIN_RAD && i->big <= BIG_MAX_RAD &&
//         i->small >= SMALL_MIN_RAD && i->small <= SMALL_MAX_RAD;
// }
// static void fail(FoldState *s, const FoldInput *i, FoldFault fault)
// {
//     hold(s, i);
//     s->park = 0;
//     s->fault = fault;
//     enter(s, FOLD_FAULT, i->ms);
// }

// void FoldingTask(FoldState *s, const FoldInput *i)
// {
//     const uint32_t now = i->ms;
//     const uint32_t elapsed = now-s->last;
//     const float dt = elapsed <= 20U ? elapsed*0.001f : 0;
//     s->last = now;
//     if (!i->enabled || i->request == FOLD_IDLE)
//     {
//         *s = (FoldState){.token=s->token, .last=now};
//         return;
//     }
//     if (s->phase == FOLD_FAULT || s->phase == FOLD_HOLDING)
//     {
//         // 反馈中断后，不能再用中断前的编码器位置作为保持目标。
//         if (!i->pair_ready || i->motor_fault) s->hold_valid = 0;
//         if (s->phase == FOLD_FAULT) return;
//     }
//     if (i->request != FOLD_OPEN && i->request != FOLD_CLOSE)
//         return fail(s,i,FOLD_INVALID);
//     // Yaw 尚未标定时按下 B 键，必须取消之前的运动目标。
//     if (i->request == FOLD_CLOSE && !FoldCalibrated())
//     {
//         if (s->phase != FOLD_HOLDING)
//         {
//             int had_control = s->hold_valid;
//             hold(s,i);
//             s->hold_valid &= had_control;
//             enter(s,FOLD_HOLDING,now);
//         }
//         s->fault = FOLD_UNCALIBRATED;
//         s->park = 0;
//         return;
//     }
//     if (s->phase == FOLD_DISABLED || s->phase == FOLD_HOLDING)
//     {
//         s->fault = FOLD_OK;
//         s->hold_valid = 0;
//         enter(s,FOLD_STARTING,now);
//     }
//     if (i->motor_fault) return fail(s,i,FOLD_AXIS_LOST);
//     if (!i->imu_valid || !isfinite(i->pitch) || !isfinite(i->pitch_rate))
//         return fail(s,i,FOLD_IMU_LOST);
//     if (s->phase == FOLD_STARTING)
//     {
//         if (now-s->since > 1000U) return fail(s,i,FOLD_TIMEOUT);
//         if (s->hold_valid && !i->pair_ready) return fail(s,i,FOLD_AXIS_LOST);
//         if (!i->pair_ready) return;
//         if (!s->hold_valid) hold(s,i);
//         if (!i->yaw_online) return;
//     }
//     if (!i->pair_ready) return fail(s,i,FOLD_AXIS_LOST);
//     if (!i->yaw_online) return fail(s,i,FOLD_YAW_LOST);
//     if (!(i->big >= BIG_MIN_RAD && i->big <= BIG_MAX_RAD &&
//           i->small >= SMALL_MIN_RAD && i->small <= SMALL_MAX_RAD) ||
//         !isfinite(i->big_rate) || !isfinite(i->small_rate) || !isfinite(i->target_pitch))
//         return fail(s,i,FOLD_INVALID);
//     if (i->request == FOLD_CLOSE && !s->park)
//     {
//         hold(s,i);
//         if (++s->token == 0) ++s->token;
//         s->park = 1;
//         enter(s,FOLD_YAW_ALIGNING,now);
//     }
//     if (i->request == FOLD_OPEN && (s->park || s->phase == FOLD_STARTING))
//     {
//         s->park = 0;
//         s->imu_control = 1;
//         s->big_ref = i->big;
//         s->small_ref = i->pitch;  // 从编码器反馈平滑切换到 IMU 反馈
//         enter(s,FOLD_DEPLOYING,now);
//     }
//     if (s->phase != FOLD_WORKING && s->phase != FOLD_STOWED && now-s->since > 15000U)
//         return fail(s,i,FOLD_TIMEOUT);

//     const int ack = i->parked && i->ack == s->token && s->token != 0;
//     switch (s->phase)
//     {
//     case FOLD_YAW_ALIGNING:
//         if (ack) enter(s,FOLD_YAW_READY,now);
//         break;
//     case FOLD_YAW_READY:
//         if (!ack) return fail(s,i,FOLD_YAW_LOST);
//         if (stable(s, fabsf(i->big_rate)<0.08f && fabsf(i->small_rate)<0.08f, now))
//             enter(s,FOLD_STOWING,now);
//         break;
//     case FOLD_STOWING:
//     case FOLD_STOWED:
//         // 更新任一关节的目标角之前，先核对本次停靠请求的到位确认。
//         if (!ack) return fail(s,i,FOLD_YAW_LOST);
//         s->big_ref = advance(s->big_ref,BIG_STOW_RAD,1.0f,dt);
//         s->small_ref = advance(s->small_ref,SMALL_STOW_RAD,1.0f,dt);
//         if (s->phase == FOLD_STOWING && stable(s,
//             fabsf(i->big-BIG_STOW_RAD)<0.03f && fabsf(i->small-SMALL_STOW_RAD)<0.03f &&
//             fabsf(i->big_rate)<0.08f && fabsf(i->small_rate)<0.08f,now))
//             enter(s,FOLD_STOWED,now);
//         break;
//     case FOLD_DEPLOYING:
//     case FOLD_SETTLING:
//     case FOLD_WORKING:
//         if ((i->small <= SMALL_MIN_RAD+0.02f && s->small_ref < i->pitch-0.01f) ||
//             (i->small >= SMALL_MAX_RAD-0.02f && s->small_ref > i->pitch+0.01f))
//             return fail(s,i,FOLD_LIMIT);
//         // 等末端的小 Pitch 跟上目标角后，再继续展开承重的大 Pitch。
//         if (fabsf(s->small_ref-i->pitch) < 0.12f)
//             s->big_ref = advance(s->big_ref,BIG_OPEN_RAD,0.7f,dt);
//         s->small_ref = advance(s->small_ref,s->phase == FOLD_WORKING ? i->target_pitch : 0,
//                                1.0f,dt);
//         if (s->phase == FOLD_WORKING)
//         {
//             if (fabsf(i->big-BIG_OPEN_RAD)>0.10f) return fail(s,i,FOLD_LIMIT);
//             break;
//         }
//         if (s->phase == FOLD_DEPLOYING && fabsf(s->big_ref-BIG_OPEN_RAD)<0.001f)
//             enter(s,FOLD_SETTLING,now);
//         if (s->phase == FOLD_SETTLING && stable(s,
//             fabsf(i->big-BIG_OPEN_RAD) <= 0.035f && fabsf(i->big_rate)<0.08f &&
//             fabsf(i->pitch)<0.035f && fabsf(i->pitch_rate)<0.08f,now))
//             enter(s,FOLD_WORKING,now);
//         break;
//     default: break;
//     }
// }
