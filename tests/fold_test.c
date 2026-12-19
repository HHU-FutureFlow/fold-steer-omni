#include "folding.h"
#include "fold_calibration.h"
#include <stdio.h>
#include <assert.h>

static FoldState s;
static FoldInput i;
static void step(void) { i.ms+=5; FoldingTask(&s,&i); }
static void start(void)
{
    s=(FoldState){0};
    i=(FoldInput){.enabled=1,.request=FOLD_OPEN,.imu_valid=1,.pair_ready=1,
        .big=BIG_STOW_RAD,.small=SMALL_STOW_RAD,.pitch=0.3f};
    step();
    assert(s.phase==FOLD_STARTING && s.hold_valid && s.big_ref==i.big);
    i.yaw_online=1;
    step();
    assert(s.phase==FOLD_DEPLOYING && s.imu_control && fabsf(s.small_ref-i.pitch)<0.006f);
    for (int n=0;n<1000;n++) { i.pitch=s.small_ref; i.big=s.big_ref; step(); }
    assert(s.phase==FOLD_WORKING && fabsf(s.small_ref)<0.001f);
}
int main(void)
{
    FoldYawDwell d = {0};
    assert(!FoldYawArrived(&d,0,1,1,0.25f,0));
    assert(!FoldYawArrived(&d,199,1,1,0.25f,0));
    assert(!FoldYawArrived(&d,200,1,1,0.25f,0.2f));
    assert(!FoldYawArrived(&d,205,1,1,0.25f,0));
    assert(!FoldYawArrived(&d,400,1,1,0.25f,0));
    assert(FoldYawArrived(&d,405,1,1,0.25f,0)==FOLD_YAW_VALID);
    assert(!FoldYawArrived(&d,410,2,1,0.25f,0));
    assert(!FoldYawArrived(&d,610,2,0,0.25f,0));
    assert(!FoldYawArrived(&d,615,2,1,0.25f,0));
    assert(!FoldYawArrived(&d,820,0,1,0.25f,0));
    start();
    i.imu_valid=0;
    step();
    assert(s.fault==FOLD_IMU_LOST && !s.imu_control);
    i.imu_valid=1;
    step();
    assert(s.phase==FOLD_FAULT);
    i.enabled=0; step();
    assert(s.phase==FOLD_DISABLED && !s.hold_valid);
    start();
    i.request=FOLD_CLOSE;
    step();
    assert(!s.imu_control && s.big_ref==i.big);
#if FOLD_YAW_VALID
    assert(FoldYawOK(0.25f,0) && !FoldYawOK(0.25f,0.2f) && !FoldYawOK(0.5f,0));
    assert(s.phase==FOLD_YAW_ALIGNING && s.park && s.token);
    i.parked=1; i.ack=s.token+1;
    for (int n=0;n<100;n++) step();
    assert(s.phase==FOLD_YAW_ALIGNING && s.big_ref==i.big);
    i.ack=s.token; step();
    assert(s.phase==FOLD_YAW_READY);
    i.big_rate=0.2f;
    for (int n=0;n<60;n++) step();
    assert(s.big_ref==i.big && s.phase==FOLD_YAW_READY);
    i.big_rate=0;
    for (int n=0;n<50;n++) step();
    assert(s.phase==FOLD_STOWING && s.big_ref<i.big);
    FoldState stowing=s;
    FoldInput saved=i;
    i.parked=0; step();
    assert(s.fault==FOLD_YAW_LOST && s.big_ref==i.big && !s.park);
    s=stowing; i=saved; i.yaw_online=0; step();
    assert(s.fault==FOLD_YAW_LOST && s.big_ref==i.big);
    s=stowing; i=saved; i.pair_ready=0; step();
    assert(s.fault==FOLD_AXIS_LOST && !s.hold_valid);
    s=stowing; i=saved;
    for (int n=0;n<800;n++) { i.big=s.big_ref; i.small=s.small_ref; step(); }
    assert(s.phase==FOLD_STOWED && s.park);
    i.request=FOLD_OPEN; step();
    assert(!s.park && s.phase==FOLD_DEPLOYING);
    i.request=FOLD_CLOSE; step();
    assert(s.token!=i.ack && s.phase==FOLD_YAW_ALIGNING);
    i.ms+=16000; step();
    assert(s.fault==FOLD_TIMEOUT);
#else
    assert(!FoldCalibrated() && !FoldYawOK(0,0));
    for (int n=0;n<4000;n++) step();
    assert(s.phase==FOLD_HOLDING && !s.park && s.fault==FOLD_UNCALIBRATED);
    assert(s.big_ref==i.big && s.small_ref==i.small);
    i.request=FOLD_OPEN; step();
    assert(s.phase==FOLD_SETTLING && s.fault==FOLD_OK && s.imu_control);
    s=(FoldState){0}; i.request=FOLD_CLOSE; step();
    assert(!s.park && !s.hold_valid);
#endif
    printf("fold tests passed, synthetic calibration flag = %d\n",FOLD_YAW_VALID);
    return 0;
}
