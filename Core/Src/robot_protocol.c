#include "robot_protocol.h"

/* 协议接收状态 */
volatile uint8_t protocol_frame_ready = 0;
volatile uint8_t protocol_frame_type = 0;
volatile uint8_t protocol_frame_length = 0;
volatile uint8_t protocol_frame_payload[32] = {0};

/* CRC8：多项式 0x07，初始值 0x00 */
uint8_t Protocol_CRC8(uint8_t *data, uint16_t length)
{
    uint8_t crc = 0;

    for (uint16_t i = 0; i < length; i++)
    {
        crc ^= data[i];

        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x80)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07);
            }
            else
            {
                crc <<= 1;
            }
        }
    }

    return crc;
}

/* 协议解析缓冲区 */
static uint8_t protocol_buffer[36];
static uint8_t protocol_index = 0;
static uint8_t protocol_expected_length = 0;

/* 清空当前解析状态 */
static void Protocol_Reset_Parser(void)
{
    protocol_index = 0;
    protocol_expected_length = 0;
}

/* 将完整且校验正确的数据帧交给主程序 */
static void Protocol_Save_Frame(void)
{
    if (protocol_frame_ready)
    {
        return;
    }

    protocol_frame_type = protocol_buffer[1];
    protocol_frame_length = protocol_buffer[2];

    for (uint8_t i = 0; i < protocol_buffer[2]; i++)
    {
        protocol_frame_payload[i] = protocol_buffer[3 + i];
    }

    protocol_frame_ready = 1;
}

/* 逐字节解析协议帧，支持跨 USB 数据包接收 */
void Protocol_ParseByte(uint8_t byte)
{
    if (protocol_index == 0)
    {
        if (byte == 0xA5)
        {
            protocol_buffer[0] = byte;
            protocol_index = 1;
        }

        return;
    }

    /* 接收当前字节 */
    if (protocol_index >= sizeof(protocol_buffer))
    {
        Protocol_Reset_Parser();

        if (byte == 0xA5)
        {
            protocol_buffer[0] = byte;
            protocol_index = 1;
        }

        return;
    }

    protocol_buffer[protocol_index++] = byte;

    /* 收到长度字段 */
    if (protocol_index == 3)
    {
        if (protocol_buffer[2] > 32)
        {
            Protocol_Reset_Parser();

            /* 当前字节也可能是下一帧帧头 */
            if (byte == 0xA5)
            {
                protocol_buffer[0] = byte;
                protocol_index = 1;
            }

            return;
        }

        protocol_expected_length = protocol_buffer[2] + 4;
    }

    /* 等待完整数据帧 */
    if (protocol_expected_length == 0 ||
        protocol_index < protocol_expected_length)
    {
        return;
    }

    /* CRC 校验 */
    uint8_t received_crc =
        protocol_buffer[protocol_expected_length - 1];

    uint8_t calculated_crc = Protocol_CRC8(
        protocol_buffer,
        protocol_expected_length - 1
    );

    if (received_crc == calculated_crc)
    {
        Protocol_Save_Frame();
        Protocol_Reset_Parser();
        return;
    }

    /*
     * CRC 错误时重新寻找帧头。
     * 保留当前错误帧中最后一个可能的帧头及其后续字节，
     * 让解析器有机会从后续数据继续恢复。
     */
    uint8_t restart_index = 0;

    for (uint8_t i = 1; i < protocol_index; i++)
    {
        if (protocol_buffer[i] == 0xA5)
        {
            restart_index = i;
        }
    }

    if (restart_index == 0)
    {
        Protocol_Reset_Parser();
        return;
    }

    uint8_t remaining = protocol_index - restart_index;

    for (uint8_t i = 0; i < remaining; i++)
    {
        protocol_buffer[i] =
            protocol_buffer[restart_index + i];
    }

    protocol_index = remaining;
    protocol_expected_length = 0;

    /* 保留数据不足以构成长度字段时，继续等待 */
    if (protocol_index >= 3)
    {
        if (protocol_buffer[2] > 32)
        {
            Protocol_Reset_Parser();
            return;
        }

        protocol_expected_length = protocol_buffer[2] + 4;
    }
}
