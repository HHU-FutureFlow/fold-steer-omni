#include "folding.h"
#include "fold_calibration.h"
#include <assert.h>
#include <stdio.h>

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.001f);
}

int main(void)
{
    near(FoldNearestYaw(-11.9f), -11.78483f);
    near(FoldNearestYaw(-5.4f), -5.55090f);
    near(FoldNearestYaw(0.8f), 0.68303f);
    near(FoldNearestYaw(7.3f), 6.91696f);
    near(FoldNearestYaw(13.5f), 13.15089f);
    for (int n = -10; n <= 10; ++n)
    {
        const float position = 1.2f * n;
        assert(fabsf(FoldNearestYaw(position) - position) <= FOLD_YAW_PERIOD_RAD * 0.5f);
    }

    FoldYawTracker tracker = {0};
    assert(FoldTrackYaw(&tracker, 0, 1, 12.45f, 25.0f));
    const float target = FoldNearestYaw(tracker.continuous);
    assert(FoldTrackYaw(&tracker, 5, 1, -12.45f, 25.0f));
    near(tracker.continuous, 12.55f);
    near(target - tracker.continuous, 0.60089f);
    assert(FoldTrackYaw(&tracker, 10, 1, 12.45f, 25.0f));
    near(tracker.continuous, 12.45f);
    assert(!FoldTrackYaw(&tracker, 15, 0, 0.0f, 25.0f));
    assert(FoldTrackYaw(&tracker, 20, 1, -11.9f, 25.0f));
    near(FoldNearestYaw(tracker.continuous), -11.78483f);

    FoldYawDwell dwell = {0};
    assert(!FoldYawArrived(&dwell, 0, 1, 1, 0.070f, 0.0f));
    assert(!FoldYawArrived(&dwell, 5, 1, 1, 0.069f, 0.30f));
    assert(!FoldYawArrived(&dwell, 10, 1, 1, 0.069f, 0.10f));
    assert(!FoldYawArrived(&dwell, 59, 1, 1, 0.069f, 0.10f));
    assert(FoldYawArrived(&dwell, 60, 1, 1, -0.069f, 0.10f));
    assert(FoldYawArrived(&dwell, 65, 1, 1, -0.070f, 0.0f));
    assert(!FoldYawArrived(&dwell, 70, 2, 0, 0.0f, 0.0f));

    assert(!FoldYawArrived(&dwell, 1000, 2, 1, 0.10f, 0.0f));
    assert(!FoldYawArrived(&dwell, 2500, 2, 1, 0.10f, 0.0f));
    assert(!FoldYawArrived(&dwell, 2510, 2, 1, 0.069f, 0.30f));
    assert(!FoldYawArrived(&dwell, 3509, 2, 1, 0.080f, 0.30f));
    assert(FoldYawArrived(&dwell, 3510, 2, 1, 0.080f, 0.30f));
    assert(!FoldYawArrived(&dwell, 3515, 3, 1, 0.080f, 0.0f));

    FoldGate gate = {0};
    assert(!FoldGateUpdate(&gate, true, true, false, false, false, false, 0));
    assert(gate.park == FOLD_PARK_OFF);
    assert(!FoldGateUpdate(&gate, true, true, true, true, false, false, 0));
    assert(gate.park == FOLD_PARK_ALIGN && gate.request_id == 1);
    assert(!FoldGateUpdate(&gate, true, true, true, true, false, true, 2));
    assert(FoldGateUpdate(&gate, true, true, true, true, false, true, 1));
    assert(gate.park == FOLD_PARK_BRAKE);
    assert(FoldGateUpdate(&gate, true, true, true, false, false, false, 1));
    assert(FoldGateUpdate(&gate, true, true, true, false, false, false, 0));
    assert(!FoldGateUpdate(&gate, true, true, false, false, false, false, 0));
    assert(FoldGateUpdate(&gate, true, true, true, false, false, false, 0));
    assert(gate.park == FOLD_PARK_BRAKE);
    assert(FoldGateUpdate(&gate, true, true, true, false, true, false, 0));
    assert(gate.park == FOLD_PARK_LOCK);
    assert(FoldGateUpdate(&gate, true, true, true, false, false, false, 0));
    assert(gate.park == FOLD_PARK_LOCK);
    assert(!FoldGateUpdate(&gate, true, false, true, false, false, true, 1));
    assert(gate.park == FOLD_PARK_LOCK);
    assert(!FoldGateUpdate(&gate, true, false, true, true, false, true, 1));
    assert(gate.park == FOLD_PARK_OFF);
    assert(!FoldGateUpdate(&gate, true, true, true, false, false, true, 1));
    assert(gate.park == FOLD_PARK_HOLD && gate.request_id == 2);
    assert(FoldGateUpdate(&gate, true, true, true, false, false, true, 2));
    assert(!FoldGateUpdate(&gate, true, false, true, false, false, false, 2));
    assert(!FoldGateUpdate(&gate, true, true, true, false, false, true, 2));
    assert(gate.park == FOLD_PARK_HOLD && gate.request_id == 3);
    assert(FoldGateUpdate(&gate, true, true, true, false, false, true, 3));
    assert(!FoldGateUpdate(&gate, false, true, true, false, false, true, 3));
    assert(gate.park == FOLD_PARK_OFF && !gate.committed);
    FoldYawLock lock = {0};
    near(FoldYawLockError(&lock, 1, 12.45f), 0.0f);
    near(FoldYawLockError(&lock, 1, 12.55f), -0.10f);
    near(FoldYawLockError(&lock, 2, -12.45f), 0.0f);
    near(FoldYawLockError(&lock, 2, -12.50f), 0.05f);

    const float pitch_stow = 2.78267f - PITCH_ENCODER_PERIOD_RAD;
    const float pitch_open = -1.15110f;
    const float pitch_center = (pitch_stow + pitch_open) * 0.5f;
    near(PitchEncoderTurnOffset(2.78267f, pitch_center), PITCH_ENCODER_PERIOD_RAD);
    near(PitchEncoderTurnOffset(pitch_open + PITCH_ENCODER_PERIOD_RAD, pitch_center), PITCH_ENCODER_PERIOD_RAD);
    near(PitchEncoderTurnOffset(pitch_stow, pitch_center), 0.0f);
    near(PitchEncoderTurnOffset(pitch_open - PITCH_ENCODER_PERIOD_RAD, pitch_center), -PITCH_ENCODER_PERIOD_RAD);

    assert(PitchStowSettled(0.0f, 0.0f, 0.04f));
    assert(PitchStowSettled(-PITCH_STOW_MARGIN_RAD, 0.0f, 0.04f));
    assert(!PitchStowSettled(-PITCH_STOW_MARGIN_RAD - 0.001f, 0.0f, 0.04f));
    assert(!PitchStowSettled(0.05f, 0.0f, 0.04f));
    assert(!PitchStowSettled(0.0f, 0.25f, 0.04f));

    PitchDeploy deploy = {0};
    const float start = 1.00957f;
    const float deg = PITCH_ENCODER_PERIOD_RAD / 360.0f;
    near(PitchLiftAssist(50.0f * deg, 2.0f * deg, 0.20f), 0.20f);
    near(PitchLiftAssist(5.0f * deg, 2.0f * deg, 0.20f), 0.20f);
    near(PitchLiftAssist(1.0f * deg, 2.0f * deg, 0.20f), 0.10f);
    near(PitchLiftAssist(2.4f, 0.40f, 0.15f), 0.15f);
    near(PitchLiftAssist(0.20f, 0.40f, 0.15f), 0.075f);
    near(PitchLiftAssist(0.0f, 0.40f, 0.15f), 0.0f);
    near(PitchLiftAssist(-0.1f, 0.40f, 0.15f), 0.0f);
    assert(!PitchDeployUpdate(&deploy, true, false, false, false, NAN, NAN));
    assert(PitchDeployUpdate(&deploy, true, true, false, true, start, 2.62589f));
    assert(deploy.phase == DEPLOY_LIFT_SMALL);
    near(deploy.small_target_rad, 1.88223463f);
    near(deploy.small_release_rad, 1.79496816f);
    assert(PitchDeployUpdate(&deploy, true, true, false, true, start - 8.0f * deg, 2.62589f));
    assert(deploy.phase == DEPLOY_LIFT_SMALL);
    // No timeout or drift of either target while the small axis is short of clearance.
    for (int i = 0; i < 2000; ++i)
    {
        assert(PitchDeployUpdate(&deploy, true, true, false, true, start + 44.99f * deg, 2.63f));
        assert(deploy.phase == DEPLOY_LIFT_SMALL);
    }
    near(deploy.big_hold_rad, 2.62589f);
    near(deploy.small_target_rad, 1.88223463f);
    assert(!PitchDeployUpdate(&deploy, true, false, false, false, NAN, NAN));
    assert(PitchDeployUpdate(&deploy, true, true, false, true, start + 45.0f * deg, 2.63f));
    assert(deploy.phase == DEPLOY_OPEN_BIG);
    near(deploy.small_target_rad, 1.88223463f);
    // Entering the broad open window alone must not release the mechanical target.
    const float open_error = 5.1173f - (pitch_open + PITCH_ENCODER_PERIOD_RAD);
    assert(!PitchOpenStable(&deploy, 0, true, -0.10f, 0.0f));
    assert(!PitchOpenStable(&deploy, 200, true, -0.10f, 0.0f));
    assert(!PitchOpenStable(&deploy, 210, true, open_error, 0.0f));
    assert(!PitchOpenStable(&deploy, 340, true, open_error, 0.21f));
    assert(!PitchOpenStable(&deploy, 370, true, open_error, 0.0f));
    assert(!PitchOpenStable(&deploy, 500, true, -0.051f, 0.0f));
    assert(!PitchOpenStable(&deploy, 530, true, open_error, 0.0f));
    assert(!PitchOpenStable(&deploy, 660, false, open_error, 0.0f));
    for (uint32_t ms = 700; ms < 850; ++ms)
    {
        const bool stable = PitchOpenStable(&deploy, ms, true, open_error, -0.011f);
        assert(PitchDeployUpdate(&deploy, true, true, true, stable, 1.88223f, 5.1173f));
        assert(deploy.phase == DEPLOY_OPEN_BIG);
        near(deploy.small_target_rad, start + 50.0f * deg);
    }
    const bool stable = PitchOpenStable(&deploy, 850, true, open_error, -0.011f);
    assert(!PitchDeployUpdate(&deploy, true, true, true, stable, 1.88223f, 5.1173f));
    assert(deploy.phase == DEPLOY_FINISHED);
    assert(!PitchDeployUpdate(&deploy, true, true, false, false, 1.12f, 4.9f));
    assert(!PitchDeployUpdate(&deploy, false, true, false, false, 1.12f, 4.9f));
    assert(PitchDeployUpdate(&deploy, true, true, false, false, 0.98957f, 2.61f));
    near(deploy.small_target_rad, 1.86223463f);
    near(deploy.big_hold_rad, 2.61f);
    // Cancel mid-lift, skip lift if already open, and allow a new lift on a negative turn.
    assert(!PitchDeployUpdate(&deploy, false, true, false, false, 1.01f, 2.61f));
    assert(deploy.phase == DEPLOY_IDLE);
    assert(!PitchDeployUpdate(&deploy, true, true, true, true, 2.1f, 5.03f));
    assert(!PitchDeployUpdate(&deploy, false, true, false, false, -5.2f, -3.6f));
    assert(PitchDeployUpdate(&deploy, true, true, false, true, -5.2f, -3.6f));
    near(deploy.small_target_rad, -4.327335f);
    assert(PitchDeployUpdate(&deploy, true, true, false, true, -5.05f, -3.6f));
    assert(deploy.phase == DEPLOY_LIFT_SMALL);
    assert(PitchDeployUpdate(&deploy, true, true, false, true, -4.41f, -3.6f));
    assert(deploy.phase == DEPLOY_OPEN_BIG);
    puts("fold yaw, gate and Pitch deployment tests passed");
    return 0;
}
