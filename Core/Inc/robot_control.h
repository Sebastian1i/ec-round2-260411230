#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H

#include "stm32f1xx_hal.h"
#include "servo_control.h"
#include <stdint.h>

/* 机械臂运行模式 */
typedef enum
{
    ROBOT_MODE_IDLE = 0,
    ROBOT_MODE_MANUAL,
    ROBOT_MODE_AUTO,
    ROBOT_MODE_ERROR
} Robot_Mode_t;

/* 机械臂整体状态 */
typedef struct
{
    Robot_Mode_t mode;
    uint8_t initialized;
    uint8_t emergency_stop;
    uint8_t fault;
} Robot_Status_t;

/* 初始化机械臂控制模块 */
void Robot_Control_Init(void);

/* 获取机械臂当前状态 */
Robot_Status_t Robot_Get_Status(void);

/* 切换运行模式 */
HAL_StatusTypeDef Robot_Set_Mode(Robot_Mode_t mode);

/* 设置指定舵机脉宽 */
HAL_StatusTypeDef Robot_Set_Joint(Servo_ID_t id, uint16_t pulse);

/* 设置指定舵机角度 */
uint8_t Robot_Set_Joint_Angle(Servo_ID_t id, int16_t angle);

/* 获取四个关节的软件限位标志 */
uint8_t Robot_Get_Limit_Flags(void);

/* 清除四个关节的软件限位标志 */
void Robot_Clear_Limit_Flags(void);

/* 紧急停止 */
void Robot_Emergency_Stop(void);

/* 通知机械臂控制模块发生故障 */
void Robot_Report_Fault(void);

/* 清除故障状态 */
HAL_StatusTypeDef Robot_Clear_Fault(void);

#endif
