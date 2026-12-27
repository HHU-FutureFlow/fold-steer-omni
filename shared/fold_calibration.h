#pragma once
#include <math.h>
#include <stdint.h>

// 实测相邻圈停靠角为 -5.55090 和 0.68303 rad。
#define FOLD_YAW_RAD 0.68303f
#define FOLD_YAW_PERIOD_RAD 6.23393f
#define FOLD_YAW_TOL_RAD 0.06981317f // 4°
#define FOLD_YAW_RATE_MAX 0.25f    // rad/s
#define FOLD_STABLE_MS 50U
#define FOLD_YAW_MAX_WAIT_MS 1000U

enum { FOLD_PARK_OFF, FOLD_PARK_ALIGN, FOLD_PARK_HOLD, FOLD_PARK_BRAKE, FOLD_PARK_LOCK };

typedef struct {
    float angle;
    uint16_t id;
} FoldYawLock;

static inline float FoldYawLockError(FoldYawLock *lock, uint16_t request, float continuous)
{
    if (lock->id != request)
        *lock = (FoldYawLock){.angle = continuous, .id = request};
    return lock->angle - continuous;
}

static inline float FoldNearestYaw(float continuous)
{
    return continuous + remainderf(FOLD_YAW_RAD - continuous, FOLD_YAW_PERIOD_RAD);
}

typedef struct {
    float raw, continuous;
    uint32_t last_ms;
    uint8_t valid;
} FoldYawTracker;

// 编码器反馈量程和实测停靠间距是不同的物理量。
static inline int FoldTrackYaw(FoldYawTracker *t, uint32_t now, int online, float raw,
                               float wrap_rad)
{
    if (!online || !isfinite(raw))
    {
        t->valid = 0;
        return 0;
    }
    if (!t->valid)
    {
        t->raw = t->continuous = raw;
        t->last_ms = now;
        t->valid = 1;
        return 1;
    }

    const uint32_t elapsed = now - t->last_ms;
    const float delta = remainderf(raw - t->raw, wrap_rad);
    if (elapsed > 50U || fabsf(delta) > 0.15f + 45.0f * elapsed * 0.001f)
    {
        t->valid = 0;
        return 0;
    }
    t->raw = raw;
    t->continuous += delta;
    t->last_ms = now;
    return 1;
}

typedef struct {
    uint32_t entered_ms;
    uint32_t stable_ms;
    uint16_t id;
    uint8_t stable;
    uint8_t arrived;
} FoldYawDwell;

static inline int FoldYawArrived(FoldYawDwell *d, uint32_t ms, uint16_t request,
                                 int active, float error, float rate)
{
    if (!active || !request || !isfinite(error) || !isfinite(rate))
    {
        d->id = 0;
        return 0;
    }

    const int in_range = fabsf(error) <= FOLD_YAW_TOL_RAD;
    if (d->id != request)
    {
        d->id = 0;
        if (!in_range)
            return 0;
        *d = (FoldYawDwell){.entered_ms = ms, .id = request};
    }

    // 首次进窗就开始计时。短暂超差只会打断提前放行的稳定计时。
    if (in_range && fabsf(rate) <= FOLD_YAW_RATE_MAX)
    {
        if (!d->stable)
            d->stable_ms = ms;
        d->stable = 1;
    }
    else
        d->stable = 0;

    if ((d->stable && ms - d->stable_ms >= FOLD_STABLE_MS) ||
        ms - d->entered_ms >= FOLD_YAW_MAX_WAIT_MS)
        d->arrived = 1;
    return d->arrived;
}
