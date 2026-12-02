/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v2.0_Cube
  * @brief          : USB CDC interface for the virtual COM port.
  ******************************************************************************
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc_if.h"
#include <string.h>
/* USER CODE BEGIN PV */
#define USB_RX_BUFFER_SIZE 256U
#define CDC_REPLY_QUEUE_DEPTH 4U
#define CDC_REPLY_MAX_SIZE    16U
#define CDC_STATUS_MAX_SIZE   64U

static uint8_t cdc_reply_queue[CDC_REPLY_QUEUE_DEPTH][CDC_REPLY_MAX_SIZE];
static uint8_t cdc_reply_length[CDC_REPLY_QUEUE_DEPTH];
static uint8_t cdc_reply_head = 0U;
static uint8_t cdc_reply_tail = 0U;
static uint8_t cdc_reply_count = 0U;

static uint8_t cdc_status_buffer[CDC_STATUS_MAX_SIZE];
static uint16_t cdc_status_length = 0U;
static uint8_t cdc_status_pending = 0U;

static uint8_t usb_rx_buffer[USB_RX_BUFFER_SIZE];
static volatile uint16_t usb_rx_head = 0U;
static volatile uint16_t usb_rx_tail = 0U;
volatile uint32_t usb_rx_overflow_count = 0U;
/* USER CODE END PV */

/* Private variables ---------------------------------------------------------*/
uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* Private function prototypes -----------------------------------------------*/
static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t *Buf, uint32_t *Len);

/* External variables --------------------------------------------------------*/
extern USBD_HandleTypeDef hUsbDeviceFS;

/* USB CDC interface callbacks -----------------------------------------------*/
USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
    CDC_Init_FS,
    CDC_DeInit_FS,
    CDC_Control_FS,
    CDC_Receive_FS
};

static int8_t CDC_Init_FS(void)
{
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0U);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
    return (int8_t)USBD_OK;
}

static int8_t CDC_DeInit_FS(void)
{
    return (int8_t)USBD_OK;
}

static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
    (void)pbuf;
    (void)length;

    switch (cmd)
    {
        case CDC_SEND_ENCAPSULATED_COMMAND:
        case CDC_GET_ENCAPSULATED_RESPONSE:
        case CDC_SET_COMM_FEATURE:
        case CDC_GET_COMM_FEATURE:
        case CDC_CLEAR_COMM_FEATURE:
        case CDC_SET_LINE_CODING:
        case CDC_GET_LINE_CODING:
        case CDC_SET_CONTROL_LINE_STATE:
        case CDC_SEND_BREAK:
        default:
            break;
    }

    return (int8_t)USBD_OK;
}

static int8_t CDC_Receive_FS(uint8_t *Buf, uint32_t *Len)
{
    if ((Buf == 0) || (Len == 0))
    {
        return (int8_t)USBD_FAIL;
    }

    for (uint32_t i = 0U; i < *Len; i++)
    {
        uint16_t next_head = (uint16_t)((usb_rx_head + 1U) % USB_RX_BUFFER_SIZE);

        /* If full, discard the oldest byte so the newest data is retained. */
        if (next_head == usb_rx_tail)
        {
            usb_rx_tail = (uint16_t)((usb_rx_tail + 1U) % USB_RX_BUFFER_SIZE);
            usb_rx_overflow_count++;
        }

        usb_rx_buffer[usb_rx_head] = Buf[i];
        usb_rx_head = next_head;
    }

    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);

    return (int8_t)USBD_OK;
}

uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len)
{
    if (Buf == NULL || Len == 0U || Len > CDC_REPLY_MAX_SIZE)
    {
        return (uint8_t)USBD_FAIL;
    }

    if (cdc_reply_count >= CDC_REPLY_QUEUE_DEPTH)
    {
        return (uint8_t)USBD_BUSY;
    }

    memcpy(cdc_reply_queue[cdc_reply_head], Buf, Len);
    cdc_reply_length[cdc_reply_head] = (uint8_t)Len;

    cdc_reply_head =
        (uint8_t)((cdc_reply_head + 1U) % CDC_REPLY_QUEUE_DEPTH);

    cdc_reply_count++;

    return (uint8_t)USBD_OK;
}
uint8_t CDC_QueueStatus_FS(uint8_t *Buf, uint16_t Len)
{
    if (Buf == NULL || Len == 0U || Len > CDC_STATUS_MAX_SIZE)
    {
        return (uint8_t)USBD_FAIL;
    }

    memcpy(cdc_status_buffer, Buf, Len);
    cdc_status_length = Len;
    cdc_status_pending = 1U;

    return (uint8_t)USBD_OK;
}

void CDC_Tx_Service_FS(void)
{
    USBD_CDC_HandleTypeDef *hcdc;
    uint16_t length;
    uint8_t is_reply = 0U;

    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    if (hcdc == NULL || hcdc->TxState != 0U)
    {
        return;
    }

    if (cdc_reply_count > 0U)
    {
        length = cdc_reply_length[cdc_reply_tail];

        memcpy(UserTxBufferFS,
               cdc_reply_queue[cdc_reply_tail],
               length);

        is_reply = 1U;
    }
    else if (cdc_status_pending)
    {
        length = cdc_status_length;

        memcpy(UserTxBufferFS,
               cdc_status_buffer,
               length);
    }
    else
    {
        return;
    }

    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, length);

    if (USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK)
    {
        if (is_reply)
        {
            cdc_reply_tail =
                (uint8_t)((cdc_reply_tail + 1U) % CDC_REPLY_QUEUE_DEPTH);

            cdc_reply_count--;
        }
        else
        {
            cdc_status_pending = 0U;
        }
    }
}
/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */
uint8_t CDC_ReadByte(uint8_t *data)
{
    if (data == 0)
    {
        return 0U;
    }

    if (usb_rx_head == usb_rx_tail)
    {
        return 0U;
    }

    *data = usb_rx_buffer[usb_rx_tail];
    usb_rx_tail = (uint16_t)((usb_rx_tail + 1U) % USB_RX_BUFFER_SIZE);

    return 1U;
}
/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */
