#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* 协议接收状态 */
extern volatile uint8_t protocol_frame_ready;
extern volatile uint8_t protocol_frame_type;
extern volatile uint8_t protocol_frame_length;
extern volatile uint8_t protocol_frame_payload[32];

/* CRC8 校验 */
uint8_t Protocol_CRC8(uint8_t *data, uint16_t length);

/* 逐字节协议解析，支持跨 USB 数据包接收 */
void Protocol_ParseByte(uint8_t byte);

#endif
