#include "robot_protocol.h"

/* 协议帧状态 */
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
                crc = (crc << 1) ^ 0x07;
            }
            else
            {
                crc <<= 1;
            }
        }
    }

    return crc;
}

/* USB协议逐字节解析，支持跨USB数据包 */

/* USB协议逐字节解析，支持跨USB数据包 */
void Protocol_ParseByte(uint8_t byte)
{
    static uint8_t frame[36];
    static uint8_t index = 0;
    static uint8_t expected_length = 0;

    if (index == 0)
    {
        if (byte == 0xA5)
        {
            frame[index++] = byte;
        }
        return;
    }

    /* 防止帧缓冲区越界 */
    if (index >= sizeof(frame))
    {
        index = 0;
        expected_length = 0;

        if (byte == 0xA5)
        {
            frame[index++] = byte;
        }
        return;
    }

    frame[index++] = byte;

    if (index == 3)
    {
        if (frame[2] > 32)
        {
            index = 0;
            expected_length = 0;
            return;
        }

        expected_length = frame[2] + 4;
    }

    if (expected_length > 0 && index >= expected_length)
    {
        uint8_t crc = Protocol_CRC8(
            frame,
            expected_length - 1
        );

        if (crc == frame[expected_length - 1] &&
            protocol_frame_ready == 0)
        {
            protocol_frame_type = frame[1];
            protocol_frame_length = frame[2];

            for (uint8_t i = 0; i < frame[2]; i++)
            {
                protocol_frame_payload[i] = frame[3 + i];
            }

            protocol_frame_ready = 1;
        }

        index = 0;
        expected_length = 0;
    }
}

