#include <assert.h>
#include <stdio.h>
#include "referee_rx.h"

_Static_assert(sizeof(xFrameHeader) == 5, "frame header");
_Static_assert(sizeof(ext_game_robot_HP_t) == 24, "0x0003");
_Static_assert(sizeof(ext_event_data_t) == 8, "0x0101");
_Static_assert(sizeof(ext_game_robot_state_t) == 17, "0x0201");
_Static_assert(sizeof(ext_power_heat_data_t) == 14, "0x0202");
_Static_assert(sizeof(ext_game_robot_pos_t) == 12, "0x0203");
_Static_assert(sizeof(ext_buff_musk_t) == 7, "0x0204");
_Static_assert(sizeof(ext_robot_hurt_t) == 7, "0x0206");
_Static_assert(sizeof(ext_shoot_data_t) == 7, "0x0207");
_Static_assert(sizeof(Graph_Data_t) == 15 && sizeof(String_Data_t) == 45, "UI");

// 将原本交给串口 DMA 发送的数据写入测试缓冲区，测试固件实际使用的 UI 编码器。
#define RM_REFEREE_H
static uint8_t UI_Seq;
static uint8_t sent[127];
static uint16_t sent_len;

static void RefereeSend(uint8_t *data, uint16_t len)
{
    assert(len <= sizeof(sent));
    memcpy(sent, data, len);
    sent_len = len;
}

#include "referee_UI.c"

static void check_ui(uint16_t subcommand, uint16_t len)
{
    assert(sent_len == len && sent[0] == 0xa5);
    assert(sent[1] == len - 9 && sent[2] == 0);
    assert(Verify_CRC8_Check_Sum(sent, 5) && Verify_CRC16_Check_Sum(sent, len));
    assert(sent[5] == 1 && sent[6] == 3);
    assert((sent[7] | (sent[8] << 8)) == subcommand);
    assert(sent[9] == 103 && sent[10] == 0 && sent[11] == 103 && sent[12] == 1);
}

static void test_ui(void)
{
    referee_id_t id = {.Robot_ID = 103, .Cilent_ID = 0x167};
    UIDelete(&id, UI_Data_Del_ALL, 0);
    check_ui(0x0100, 17);
    assert(sent[13] == 2 && sent[14] == 0);

    Graph_Data_t line = {0};
    UILineDraw(&line, "abc", UI_Graph_ADD, 1, UI_Color_Green, 3, 10, 20, 30, 40);
    UIGraphRefresh(&id, 1, line);
    check_ui(0x0101, 30);
    const uint8_t expected[] = {'c', 'b', 'a', 0x41, 8, 0, 0, 3, 0x28, 0x80, 2, 0, 0x78, 0, 5};
    assert(memcmp(sent + 13, expected, sizeof(expected)) == 0);
    UIGraphRefresh(&id, 7, line, line, line, line, line, line, line);
    check_ui(0x0104, 120);
    assert(memcmp(sent + 13 + 6 * 15, expected, sizeof(expected)) == 0);

    String_Data_t label = {0};
    UICharDraw(&label, "txt", UI_Graph_ADD, 2, UI_Color_White, 16, 2, 10, 20, "RM%d", 27);
    UICharRefresh(&id, label);
    check_ui(0x0110, 60);
    assert(label.Graph_Control.details_b == 4 && memcmp(sent + 28, "RM27", 4) == 0);
}

static uint16_t frame(uint8_t *buf, uint16_t cmd, const uint8_t *payload, uint8_t len)
{
    buf[0] = 0xa5;
    buf[1] = len;
    buf[2] = 0;
    buf[3] = 1;
    Append_CRC8_Check_Sum(buf, 5);
    buf[5] = cmd & 0xff;
    buf[6] = cmd >> 8;
    memcpy(buf + 7, payload, len);
    Append_CRC16_Check_Sum(buf, len + 9);
    return len + 9;
}

int main(void)
{
    test_ui();
    referee_info_t info = {0};
    uint8_t buf[255];
    const uint8_t state[] = {103, 2, 0x2c, 1, 0x90, 1, 40, 0, 160, 0, 80, 0,
                             0, 0, 0xf0, 0x41, 5};
    const uint8_t heat[] = {1, 2, 3, 4, 0, 0, 0x48, 0x42, 55, 0, 22, 0, 33, 0};
    const uint8_t shot[] = {1, 1, 8, 0, 0, 0x90, 0x41};
    uint16_t n = frame(buf, 0x0201, state, sizeof(state));
    for (uint16_t i = 0; i < n; ++i)
        assert(!RefereeDecode(&info, buf, i).valid);
    n += frame(buf + n, 0x0202, heat, sizeof(heat));
    n += frame(buf + n, 0x0202, heat, sizeof(heat));
    n += frame(buf + n, 0x0207, shot, sizeof(shot));
    RefereeRxUpdates updates = RefereeDecode(&info, buf, n);
    assert(updates.valid && updates.state && updates.power_count == 2);
    assert(info.GameRobotState.robot_id == 103 && info.GameRobotState.current_HP == 300);
    assert(info.GameRobotState.chassis_power_limit == 80 && info.GameRobotState.bullet_speed_limit == 30);
    assert(info.GameRobotState.power_management_shooter_output == 1);
    assert(info.PowerHeatData.buffer_energy == 55 && info.PowerHeatData.shooter_17mm_barrel_heat == 22);
    assert(info.PowerHeatData.shooter_42mm_barrel_heat == 33 && info.ShootData.initial_speed == 18);

    // 旧版长度的报文、已移除的命令和损坏的帧均不能刷新功率反馈。
    const uint8_t zeros[17] = {0};
    n = frame(buf, 0x0201, zeros, 13);
    n += frame(buf + n, 0x0202, zeros, 16);
    n += frame(buf + n, 0x0102, zeros, 4);
    n += frame(buf + n, 0x0205, zeros, 2);
    updates = RefereeDecode(&info, buf, n);
    assert(!updates.valid && !updates.state && !updates.power_count);
    assert(info.GameRobotState.robot_id == 103 && info.PowerHeatData.buffer_energy == 55);
    n = frame(buf, 0x0201, zeros, 17);
    buf[4] ^= 1;
    Append_CRC16_Check_Sum(buf, n);
    assert(!RefereeDecode(&info, buf, n).valid);
    n = frame(buf, 0x0202, zeros, 14);
    buf[n - 1] ^= 1;
    assert(!RefereeDecode(&info, buf, n).valid);
    buf[2] = 0xff;
    Append_CRC8_Check_Sum(buf, 5);
    Append_CRC16_Check_Sum(buf, n);
    n += frame(buf + n, 0x0207, shot, sizeof(shot));
    updates = RefereeDecode(&info, buf, n);
    assert(updates.valid && !updates.power_count && !updates.state && info.CmdID == 0x0207);

    const uint8_t custom[] = {0, 2, 3, 0, 4, 0, 1, 2, 3, 4, 5};
    n = frame(buf, 0x0301, custom, sizeof(custom));
    assert(RefereeDecode(&info, buf, n).valid);
    assert(info.ReceiveData.datahead.sender_id == 3 && info.ReceiveData.datahead.receiver_id == 4);
    assert(info.ReceiveData.Data.data[4] == 5);
    n = frame(buf, 0x0301, custom, 8);
    assert(!RefereeDecode(&info, buf, n).valid);
    puts("Referee 2027 V1.0.0 tests passed");
    return 0;
}
