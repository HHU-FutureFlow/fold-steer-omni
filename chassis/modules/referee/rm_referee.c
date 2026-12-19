/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rm_referee.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"

static DaemonInstance *referee_daemon;
static volatile RefereePowerStatus power_status;

uint8_t RefereeIsOnline(void)
{
    return referee_daemon && DaemonIsOnline(referee_daemon);
}

RefereePowerStatus RefereeGetPowerStatus(void)
{
    RefereePowerStatus status = power_status;
    uint32_t now = HAL_GetTick();
    status.state_valid &= (now - status.state_tick <= 300U);
    status.power_valid &= (now - status.power_tick <= 300U);
    return status;
}

#define RE_RX_BUFFER_SIZE 255u // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static referee_info_t referee_info;			  // 裁判系统数据

static void RefereeRxCallback(void)
{
    if (!referee_usart_instance || !referee_daemon)
        return;

    RefereeRxUpdates updates = RefereeDecode(&referee_info, referee_usart_instance->recv_buff,
                                            referee_usart_instance->recv_len);
    if (updates.valid)
        DaemonReload(referee_daemon);
    if (updates.state)
    {
        power_status.state_tick = HAL_GetTick();
        power_status.state_valid = 1U;
    }
    if (updates.power_count)
    {
        power_status.power_tick = HAL_GetTick();
        power_status.power_valid = 1U;
        power_status.power_seq += updates.power_count;
    }
}

// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg)
{
	USARTServiceInit(referee_usart_instance);
	LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
	USART_Init_Config_s conf;
	conf.module_callback = RefereeRxCallback;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // mx 255(u8)
	referee_usart_instance = USARTRegister(&conf);

	Daemon_Init_Config_s daemon_conf = {
		.callback = RefereeLostCallback,
		.owner_id = referee_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	referee_daemon = DaemonRegister(&daemon_conf);

	return &referee_info;
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(115);
}
