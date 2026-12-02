
#include "robot_control.h"
#include "servo_control.h"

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
    robot_status.initialized = 0;
    robot_status.emergency_stop = 0;
    robot_status.fault = 0;

    Servo_Control_Init();

    Servo_Angle_Config_t config;

    config.min_angle = 0;
    config.max_angle = 1800;
    config.reverse = 0;

    /* A1～A3 临时控制参数 */
    config.min_pulse = 1500;
    config.max_pulse = 2000;

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!Servo_Set_Angle_Config((Servo_ID_t)i, config))
        {
            robot_status.fault = 1;
            robot_status.mode = ROBOT_MODE_ERROR;
            return;
        }
    }

    /* A4 夹爪临时控制参数 */
    config.min_pulse = 900;
    config.max_pulse = 1000;

    if (!Servo_Set_Angle_Config(SERVO_A4, config))
    {
        robot_status.fault = 1;
        robot_status.mode = ROBOT_MODE_ERROR;
        return;
    }

    /* 设置四路初始脉宽，与软件初始角度0对应 */
    for (uint8_t i = 0; i < SERVO_COUNT; i++)
    {
        uint16_t initial_pulse =
            (i == SERVO_A4) ? 900 : 1500;

        if (Servo_Set_Pulse((Servo_ID_t)i, initial_pulse) != HAL_OK)
        {
            robot_status.fault = 1;
            robot_status.mode = ROBOT_MODE_ERROR;
            return;
        }
    }

    robot_status.initialized = 1;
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

/* 设置指定舵机脉宽 */
HAL_StatusTypeDef Robot_Set_Joint(Servo_ID_t id, uint16_t pulse)
{
    if (!robot_status.initialized ||
        robot_status.emergency_stop ||
        robot_status.fault)
    {
        return HAL_ERROR;
    }

    return Servo_Set_Pulse(id, pulse);
}

/* 设置指定舵机角度 */
uint8_t Robot_Set_Joint_Angle(Servo_ID_t id, int16_t angle)
{
    if (!robot_status.initialized ||
        robot_status.emergency_stop ||
        robot_status.fault)
    {
        return 0;
    }

    return Servo_Set_Angle(id, angle);
}

/* 获取四个关节的软件限位标志 */
uint8_t Robot_Get_Limit_Flags(void)
{
    return Servo_Get_Limit_Flags();
}

/* 清除四个关节的软件限位标志 */
void Robot_Clear_Limit_Flags(void)
{
    Servo_Clear_Limit_Flags();
}

/* 紧急停止 */
void Robot_Emergency_Stop(void)
{
    robot_status.emergency_stop = 1;
    robot_status.mode = ROBOT_MODE_ERROR;
}

/* 通知控制模块发生故障 */
void Robot_Report_Fault(void)
{
    robot_status.fault = 1;
    robot_status.mode = ROBOT_MODE_ERROR;
}

/* 清除故障，不解除急停 */
HAL_StatusTypeDef Robot_Clear_Fault(void)
{
    if (robot_status.initialized == 0)
    {
        return HAL_ERROR;
    }

    robot_status.fault = 0;
    robot_status.emergency_stop = 0;
    robot_status.mode = ROBOT_MODE_IDLE;

    return HAL_OK;
}
