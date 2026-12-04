#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* 舵机编号 */
typedef enum
{
    SERVO_A1 = 0,
    SERVO_A2,
    SERVO_A3,
    SERVO_A4,
    SERVO_COUNT
} Servo_ID_t;

/* 舵机脉宽配置 */
typedef struct
{
    uint16_t min_pulse;
    uint16_t max_pulse;
    uint16_t center_pulse;
} Servo_Config_t;

/* 舵机角度映射与软件限位配置 */
typedef struct
{
    int16_t min_angle;       /* 最小角度，单位 0.1° */
    int16_t max_angle;       /* 最大角度，单位 0.1° */
    uint16_t min_pulse;      /* 最小脉宽，单位 us */
    uint16_t max_pulse;      /* 最大脉宽，单位 us */
    uint8_t reverse;         /* 0：正向，1：反向 */
} Servo_Angle_Config_t;

/* 模块初始化 */
void Servo_Control_Init(void);

/* 设置单个舵机脉宽 */
HAL_StatusTypeDef Servo_Set_Pulse(
    Servo_ID_t id,
    uint16_t pulse
);

/* 设置单个舵机脉宽配置 */
HAL_StatusTypeDef Servo_Set_Config(
    Servo_ID_t id,
    Servo_Config_t config
);

/* 获取当前舵机脉宽配置 */
Servo_Config_t Servo_Get_Config(Servo_ID_t id);

/* 设置角度映射参数 */
uint8_t Servo_Set_Angle_Config(
    Servo_ID_t id,
    Servo_Angle_Config_t config
);

/* 设置舵机角度 */
uint8_t Servo_Set_Angle(
    Servo_ID_t id,
    int16_t angle
);

/* 按软件限位约束目标角度 */
int16_t Servo_Clamp_Angle(
    Servo_ID_t id,
    int16_t angle
);

/* 获取软件限位标志，bit0～bit3 对应 A1～A4 */
uint8_t Servo_Get_Limit_Flags(void);

/* 清除软件限位标志 */
void Servo_Clear_Limit_Flags(void);

#endif
