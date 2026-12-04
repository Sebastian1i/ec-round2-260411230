/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.h
  * @version        : v2.0_Cube
  * @brief          : Header for usbd_cdc_if.c file.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __USBD_CDC_IF_H__
#define __USBD_CDC_IF_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc.h"

/* CDC 接收和发送缓冲区大小 */
#define APP_RX_DATA_SIZE  1024
#define APP_TX_DATA_SIZE  1024

/* CDC 接口回调 */
extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;

/* CDC 数据发送 */
uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);

/* 保存最新状态帧 */
uint8_t CDC_QueueStatus_FS(uint8_t *Buf, uint16_t Len);

/* USB 非阻塞发送服务 */
void CDC_Tx_Service_FS(void);

/* 从 USB 接收缓冲区读取一个字节 */
uint8_t CDC_ReadByte(uint8_t *data);

#ifdef __cplusplus
}
#endif

#endif /* __USBD_CDC_IF_H__ */
