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

/* 舵机校准参数 */
typedef struct
{
    uint16_t min_pulse;
    uint16_t max_pulse;
    uint16_t center_pulse;
} Servo_Config_t;

/* 模块初始化 */
void Servo_Control_Init(void);

/* 设置单个舵机脉冲宽度 */
HAL_StatusTypeDef Servo_Set_Pulse(Servo_ID_t id, uint16_t pulse);

/* 设置单个舵机的校准参数 */
HAL_StatusTypeDef Servo_Set_Config(
    Servo_ID_t id,
    Servo_Config_t config
);

/* 获取当前舵机配置 */
Servo_Config_t Servo_Get_Config(Servo_ID_t id);

#endif
