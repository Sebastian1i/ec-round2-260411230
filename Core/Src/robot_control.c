#include "robot_control.h"
#include "servo_control.h"

/* TIM2 由 main.c 初始化 */
extern TIM_HandleTypeDef htim2;

/* 机械臂当前状态 */
static Robot_Status_t robot_status =
{
    .mode = ROBOT_MODE_IDLE,
    .initialized = 0,
    .emergency_stop = 0,
    .fault = 0
};

/* 停止全部四路 PWM 输出 */
static void Robot_Stop_All_PWM(void)
{
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);
}

/* 初始化机械臂控制模块 */
void Robot_Control_Init(void)
{
    robot_status.mode = ROBOT_MODE_IDLE;
    robot_status.initialized = 0;
    robot_status.emergency_stop = 0;
    robot_status.fault = 0;

    Servo_Control_Init();

    Servo_Angle_Config_t config = {0};

    /*
     * 最终实测 PWM 标定：
     * A1 右肩：1200～1900 us，软件回零取中值 1550 us
     * A2 底座舵盘：500～2500 us，软件回零取中值 1500 us
     * A3 左肩：1500～1900 us，软件回零取中值 1700 us
     * A4 夹爪：900～1000 us，软件回零取最小值 900 us
     *
     * 逻辑角度统一使用 0.1°；0～1800 仅作为映射坐标，
     * 不代表已经测量出机械绝对角度或旋转方向。
     */
    config.min_angle = 0;
    config.max_angle = 1800;
    config.reverse = 0;

    config.min_pulse = 1200;
    config.max_pulse = 1900;
    if (!Servo_Set_Angle_Config(SERVO_A1, config))
        goto init_failed;

    config.min_pulse = 500;
    config.max_pulse = 2500;
    if (!Servo_Set_Angle_Config(SERVO_A2, config))
        goto init_failed;

    config.min_pulse = 1500;
    config.max_pulse = 1900;
    if (!Servo_Set_Angle_Config(SERVO_A3, config))
        goto init_failed;

    config.min_pulse = 900;
    config.max_pulse = 1000;
    if (!Servo_Set_Angle_Config(SERVO_A4, config))
        goto init_failed;

    /* 软件位置与上电 PWM 一致：A1/A2/A3 取中值，A4 取最小值。 */
    const uint16_t initial_pulse[SERVO_COUNT] =
    {
        1550U, 1500U, 1700U, 900U
    };

    for (uint8_t i = 0; i < SERVO_COUNT; i++)
    {
        if (Servo_Set_Pulse((Servo_ID_t)i, initial_pulse[i]) != HAL_OK)
            goto init_failed;
    }

    robot_status.initialized = 1;
    return;

init_failed:
    robot_status.fault = 1;
    robot_status.mode = ROBOT_MODE_ERROR;
    Robot_Stop_All_PWM();
    return;

}

/* 获取机械臂当前状态 */
Robot_Status_t Robot_Get_Status(void)
{
    return robot_status;
}

/* 设置机械臂运行模式 */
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

/* 紧急停止：停止全部 PWM 并进入故障状态 */
void Robot_Emergency_Stop(void)
{
    robot_status.emergency_stop = 1;
    robot_status.fault = 1;
    robot_status.mode = ROBOT_MODE_ERROR;

    Robot_Stop_All_PWM();
}

/* 报告故障：停止全部 PWM 并进入故障状态 */
void Robot_Report_Fault(void)
{
    robot_status.fault = 1;
    robot_status.mode = ROBOT_MODE_ERROR;

    Robot_Stop_All_PWM();
}

/*
 * 清除故障状态。
 * 本函数只清除软件故障标志，不负责重新启动 PWM。
 * PWM 重新启动必须由上层确认故障原因已排除后执行。
 */
HAL_StatusTypeDef Robot_Clear_Fault(void)
{
    if (!robot_status.initialized)
    {
        return HAL_ERROR;
    }

    robot_status.fault = 0;
    robot_status.emergency_stop = 0;
    robot_status.mode = ROBOT_MODE_IDLE;

    return HAL_OK;
}
