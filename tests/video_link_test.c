#include <stdint.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define __packed __attribute__((packed, gcc_struct))
typedef int UART_HandleTypeDef, DaemonInstance, Subscriber_t, Publisher_t, CANCommInstance;
typedef int BMI088Instance, BMI088_Data_t, Bullet_Speed_e, Enemy_Color_e;
typedef struct { float YawTotalAngle, Pitch; } attitude_t;
typedef struct { uint8_t recv_buff[25]; unsigned recv_len; } USARTInstance;
typedef struct { void (*module_callback)(void); UART_HandleTypeDef *usart_handle; int recv_buff_size; } USART_Init_Config_s;
typedef struct { int reload_count; void (*callback)(void *); void *owner_id; } Daemon_Init_Config_s;
typedef struct { struct { int *can_handle; int tx_id,rx_id; } can_config; int recv_data_len,send_data_len; } CANComm_Init_Config_s;
static int huart6, hcan1, timer;
static USARTInstance uart;
#define USARTRegister(c) (&uart)
#define USARTServiceInit(c) ((void)0)
#define USARTConfigure(...) 0
#define UART_STOPBITS_2 2
#define HAL_OK 0
#define Error_Handler() assert(0)
#define DaemonRegister(c) (&timer)
#define DaemonIsOnline(d) (*(d)>0)
#define DaemonReload(d) (*(d)=10)
#define __get_PRIMASK() 0
#define __disable_irq()
#define __set_PRIMASK(x)
#define LOGINFO(...)
#define LOGERROR(...)
#define LOGWARNING(...)
#define PubRegister(...) NULL
#define SubRegister(...) NULL
#define CANCommInit(...) NULL
#define CANCommGet(...) (&chassis_fetch_data)
#define CANCommSend(...)
#define SubGetMessage(...)
#define PubPushMessage(...)
#define RAD_2_DEGREE 57.29578f
#define SMALL_AMU_30 30
#include "../gimbal/modules/remote/remote_control.c"
#include "../gimbal/application/cmd/robot_cmd.c"

volatile float dbg_bullet_speed, sp_rx_freq_hz, sp_rx_dt_ms, sp_rx_dt_max_ms;
volatile uint32_t sp_rx_tick_ms, sp_rx_frame_cnt;
uint32_t HAL_GetTick(void) { return 10; }
static uint8_t mode;
static SP_VisionToGimbal_t sp;
void SPProtocolSetMode(uint8_t m) { mode=m; }
void SPProtocolSetBullet(float s,uint16_t c) {}
const SP_VisionToGimbal_t *SPProtocolGetRecv(void) { return &sp; }
uint8_t SPProtocolIsOnline(void) { return 1; }

// Encode wire bytes independently of the decoder bitfields and CRC table.
static void frame(unsigned sw, unsigned pause, int wheel, int x, int keys, unsigned fn)
{
    uint8_t *b=uart.recv_buff;
    memset(b,0,25);
    b[0]=0xa9; b[1]=0x53;
    uint64_t bits=(1024+x) | (1024ULL<<11) | (1024ULL<<22) | (1024ULL<<33)
        | ((uint64_t)sw<<44) | ((uint64_t)pause<<46) | ((uint64_t)(1024+wheel)<<49)
        | ((uint64_t)(fn&3)<<47) | ((uint64_t)(fn>>2)<<60);
    memcpy(b+2,&bits,8);
    b[10]=66; b[17]=keys; b[18]=keys>>8;
    uint16_t crc=0xffff;
    for(int i=0;i<19;i++){
        crc^=b[i];
        for(int j=0;j<8;j++) crc=(crc>>1)^((crc&1)?0x8408:0);
    }
    b[19]=crc; b[20]=crc>>8;
    uart.recv_len=21;
}
static void tick(void)
{
    RemoteDataRxCallback();
    RobotCMDTask();
    assert(shoot_cmd_send.shoot_mode==SHOOT_OFF && shoot_cmd_send.load_mode==LOAD_STOP);
}
int main(void)
{
    RobotCMDInit();
    assert(!RemoteControlIsOnline());
    frame(0,0,0,0,0,0);
    uart.recv_len=20; RemoteDataRxCallback();
    uart.recv_len=21; uart.recv_buff[10]^=1; RemoteDataRxCallback();
    frame(3,0,0,0,0,0); RemoteDataRxCallback();
    assert(!RemoteControlIsOnline());
    frame(2,0,0,0,0,0); tick();
    frame(2,1,0,0,0,0); tick();
    assert(robot_state==ROBOT_READY && gimbal_cmd_send.gimbal_mode==GIMBAL_ZERO_FORCE);
    frame(2,0,0,100,0,1); tick();
    assert(chassis_cmd_send.vx==3000 && chassis_cmd_send.chassis_mode==CHASSIS_FOLLOW_GIMBAL_YAW);
    frame(0,0,0,0,1,2); tick();
    assert(chassis_cmd_send.vx==0 && chassis_cmd_send.vy>0 && chassis_cmd_send.chassis_mode==CHASSIS_NO_FOLLOW);
    assert(gimbal_cmd_send.gimbal_mode==GIMBAL_GYRO_MODE && gimbal_cmd_send.yaw==1);
    RobotCMDTask(); assert(gimbal_cmd_send.yaw==1);
    // A fresh G press in C mode grants permission; leaving C cancels it.
    frame(0,0,0,0,1<<Key_G,0); tick();
    assert(keyboard_shoot_allowed);
    frame(0,0,0,0,0,0); tick();
    sp.mode=2; sp.yaw=0.5f;
    frame(1,0,0,0,0,0); tick();
    assert(mode==1 && chassis_cmd_send.vy==0 && gimbal_cmd_send.yaw>28);
    assert(!keyboard_shoot_allowed && !video_keyboard_active);
    frame(2,0,0,0,0,4); tick();
    assert(!mode && chassis_cmd_send.chassis_mode==CHASSIS_ROTATE);
    frame(2,0,400,0,0,0); RemoteDataRxCallback();
    frame(2,0,0,0,0,0); tick();
    assert(robot_state==ROBOT_STOP && chassis_cmd_send.chassis_mode==CHASSIS_ZERO_FORCE);
    tick(); frame(2,1,0,0,0,0); tick(); assert(robot_state==ROBOT_READY);
    timer=0; RobotCMDTask(); assert(robot_state==ROBOT_STOP);
    RemoteDataLostCallback(NULL);
    frame(2,1,0,0,0,0); tick(); tick(); assert(robot_state==ROBOT_STOP);
    frame(2,0,0,0,0,0); tick();
    frame(2,1,0,200,0,0); tick(); assert(robot_state==ROBOT_STOP);
    frame(2,0,0,0,0,0); tick();
    frame(2,1,0,0,0,0); tick(); assert(robot_state==ROBOT_READY);
    tick(); assert(chassis_cmd_send.chassis_mode==CHASSIS_NO_FOLLOW);
    puts("video link tests passed");
}

