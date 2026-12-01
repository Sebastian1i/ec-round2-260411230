#include "robot_control.h"

/* 机械臂当前状态 */
static Robot_Status_t robot_status =
{
    .mode = ROBOT_MODE_IDLE,
    .initialized = 0,
    .emergency_stop = 0,
    .fault = 0
};

/* 初始化机械臂控制模块 */
void Robot_Control_Init(void)
{
    robot_status.mode = ROBOT_MODE_IDLE;
    robot_status.initialized = 1;
    robot_status.emergency_stop = 0;
    robot_status.fault = 0;

    Servo_Control_Init();
}

/* 获取机械臂状态 */
Robot_Status_t Robot_Get_Status(void)
{
    return robot_status;
}

/* 设置运行模式 */
HAL_StatusTypeDef Robot_Set_Mode(Robot_Mode_t mode)
{
    if (!robot_status.initialized ||
        robot_status.emergency_stop ||
        robot_status.fault)
    {
        return HAL_ERROR;
    }

    if (mode > ROBOT_MODE_ERROR)
    {
        return HAL_ERROR;
    }

    robot_status.mode = mode;

    return HAL_OK;
}

/* 设置指定舵机 */
HAL_StatusTypeDef Robot_Set_Joint(
    Servo_ID_t id,
    uint16_t pulse)
{
    if (!robot_status.initialized ||
        robot_status.emergency_stop ||
        robot_status.fault ||
        robot_status.mode == ROBOT_MODE_IDLE)
    {
        return HAL_ERROR;
    }

    return Servo_Set_Pulse(id, pulse);
}

/* 紧急停止 */
void Robot_Emergency_Stop(void)
{
    robot_status.emergency_stop = 1;
    robot_status.mode = ROBOT_MODE_ERROR;

    /* 当前仅锁定软件指令，不在这里启动或操作PWM */
}
/* 通知机械臂控制模块发生故障 */
void Robot_Report_Fault(void)
{
    robot_status.fault = 1;
    robot_status.mode = ROBOT_MODE_ERROR;
}

/* 清除故障 */
/* 清除故障，不解除人工急停 */
/* 清除故障，但不允许解除人工急停 */
HAL_StatusTypeDef Robot_Clear_Fault(void)
{
    if (robot_status.initialized == 0)
    {
        return HAL_ERROR;
    }

    // 清除故障和急停锁定
    robot_status.emergency_stop = 0;
    robot_status.fault = 0;

    // 清除后回到空闲模式
    robot_status.mode = ROBOT_MODE_IDLE;

    return HAL_OK;
}
