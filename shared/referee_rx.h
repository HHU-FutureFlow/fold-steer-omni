#ifndef REFEREE_RX_H
#define REFEREE_RX_H

#include "referee_protocol.h"
#include "crc_ref.h"
#include <string.h>

#pragma pack(1)
typedef struct
{
	uint8_t Robot_Color;		// 机器人颜色
	uint16_t Robot_ID;			// 本机器人ID
	uint16_t Cilent_ID;			// 本机器人对应的客户端ID
	uint16_t Receiver_Robot_ID; // 机器人车间通信时接收者的ID，必须和本机器人同颜色
} referee_id_t;

// 此结构体包含裁判系统接收数据以及UI绘制与机器人车间通信的相关信息
typedef struct
{
	referee_id_t referee_id;

	xFrameHeader FrameHeader; // 接收到的帧头信息
	uint16_t CmdID;
	ext_game_state_t GameState;							   // 0x0001
	ext_game_result_t GameResult;						   // 0x0002
	ext_game_robot_HP_t GameRobotHP;					   // 0x0003
	ext_event_data_t EventData;							   // 0x0101
	ext_game_robot_state_t GameRobotState;				   // 0x0201
	ext_power_heat_data_t PowerHeatData;				   // 0x0202
	ext_game_robot_pos_t GameRobotPos;					   // 0x0203
	ext_buff_musk_t BuffMusk;							   // 0x0204
	ext_robot_hurt_t RobotHurt;							   // 0x0206
	ext_shoot_data_t ShootData;							   // 0x0207

	// 自定义交互数据的接收
	Communicate_ReceiveData_t ReceiveData;

	uint8_t init_flag;

} referee_info_t;
#pragma pack()

typedef struct
{
    uint8_t valid;
    uint8_t state;
    uint16_t power_count;
} RefereeRxUpdates;

// 仅允许完整、长度匹配的数据更新对应字段，防止旧版报文覆盖新数据。
static inline uint8_t RefereeCopy(void *dst, size_t size, const uint8_t *data, uint16_t len)
{
    if (len != size)
        return 0;
    memcpy(dst, data, size);
    return 1;
}

static inline uint8_t RefereeDecodePayload(referee_info_t *info, uint16_t cmd,
                                          const uint8_t *data, uint16_t len)
{
    switch (cmd)
    {
    case ID_game_state:
        return RefereeCopy(&info->GameState, sizeof(info->GameState), data, len);
    case ID_game_result:
        return RefereeCopy(&info->GameResult, sizeof(info->GameResult), data, len);
    case ID_game_robot_survivors:
        return RefereeCopy(&info->GameRobotHP, sizeof(info->GameRobotHP), data, len);
    case ID_event_data:
        return RefereeCopy(&info->EventData, sizeof(info->EventData), data, len);
    case ID_game_robot_state:
        return RefereeCopy(&info->GameRobotState, sizeof(info->GameRobotState), data, len);
    case ID_power_heat_data:
        return RefereeCopy(&info->PowerHeatData, sizeof(info->PowerHeatData), data, len);
    case ID_game_robot_pos:
        return RefereeCopy(&info->GameRobotPos, sizeof(info->GameRobotPos), data, len);
    case ID_buff_musk:
        return RefereeCopy(&info->BuffMusk, sizeof(info->BuffMusk), data, len);
    case ID_robot_hurt:
        return RefereeCopy(&info->RobotHurt, sizeof(info->RobotHurt), data, len);
    case ID_shoot_data:
        return RefereeCopy(&info->ShootData, sizeof(info->ShootData), data, len);
    case ID_student_interactive:
        // 0x0301 也承载 UI 等数据，只接收 0x0200~0x02FF 的机器人间通信。
        if (len < LEN_interactive_header || data[1] != 0x02)
            return 0;
        return RefereeCopy(&info->ReceiveData, sizeof(info->ReceiveData), data, len);
    default:
        return 0;
    }
}

// 一个 UART 空闲中断可能收到多帧。长度为小端 16 位，校验前先检查剩余字节数。
static inline RefereeRxUpdates RefereeDecode(referee_info_t *info, uint8_t *buf, uint16_t remaining)
{
    RefereeRxUpdates updates = {0};
    const uint16_t overhead = LEN_HEADER + LEN_CMDID + LEN_TAIL;
    while (remaining >= overhead)
    {
        uint16_t len = buf[DATA_LENGTH] | ((uint16_t)buf[DATA_LENGTH + 1] << 8);
        if (buf[SOF] != REFEREE_SOF || len > remaining - overhead ||
            !Verify_CRC8_Check_Sum(buf, LEN_HEADER) ||
            !Verify_CRC16_Check_Sum(buf, overhead + len))
        {
            ++buf;
            --remaining;
            continue;
        }

        uint16_t cmd = buf[CMD_ID_Offset] | ((uint16_t)buf[CMD_ID_Offset + 1] << 8);
        if (RefereeDecodePayload(info, cmd, buf + DATA_Offset, len))
        {
            memcpy(&info->FrameHeader, buf, LEN_HEADER);
            info->CmdID = cmd;
            updates.valid = 1;
            if (cmd == ID_game_robot_state)
                updates.state = 1;
            if (cmd == ID_power_heat_data)
                ++updates.power_count;
        }
        buf += overhead + len;
        remaining -= overhead + len;
    }
    return updates;
}

#endif
