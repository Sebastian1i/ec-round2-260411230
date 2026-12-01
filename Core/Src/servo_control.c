
#include "servo_control.h"

/* TIM2 由 main.c 中的 CubeMX 初始化 */
extern TIM_HandleTypeDef htim2;

/* 四路舵机对应的定时器通道 */
static const uint32_t servo_channels[SERVO_COUNT] =
{
    TIM_CHANNEL_1,  /* A1 - PA0 */
    TIM_CHANNEL_2,  /* A2 - PA1 */
    TIM_CHANNEL_3,  /* A3 - PA2 */
    TIM_CHANNEL_4   /* A4 - PA3 */
};

/*
 * 校准参数暂不设置默认值。
 * 必须完成安全行程校准后，才能配置各舵机范围。
 */
static Servo_Config_t servo_configs[SERVO_COUNT] = {0};

/* 初始化舵机控制模块 */
void Servo_Control_Init(void)
{
    for (uint8_t i = 0; i < SERVO_COUNT; i++)
    {
        servo_configs[i].min_pulse = 0;
        servo_configs[i].max_pulse = 0;
        servo_configs[i].center_pulse = 0;
    }
}

/* 设置舵机校准参数 */
HAL_StatusTypeDef Servo_Set_Config(
    Servo_ID_t id,
    Servo_Config_t config)
{
    if (id >= SERVO_COUNT)
    {
        return HAL_ERROR;
    }

    if (config.min_pulse >= config.max_pulse)
    {
        return HAL_ERROR;
    }

    if (config.center_pulse < config.min_pulse ||
        config.center_pulse > config.max_pulse)
    {
        return HAL_ERROR;
    }

    servo_configs[id] = config;

    return HAL_OK;
}

/* 设置单个舵机脉冲宽度 */
HAL_StatusTypeDef Servo_Set_Pulse(
    Servo_ID_t id,
    uint16_t pulse)
{
    if (id >= SERVO_COUNT)
    {
        return HAL_ERROR;
    }

    /* 未完成校准时禁止写入 */
    if (servo_configs[id].max_pulse == 0)
    {
        return HAL_ERROR;
    }

    /* 禁止超出已配置的安全范围 */
    if (pulse < servo_configs[id].min_pulse ||
        pulse > servo_configs[id].max_pulse)
    {
        return HAL_ERROR;
    }

    /* 仅更新比较寄存器，不启动 PWM */
    __HAL_TIM_SET_COMPARE(
        &htim2,
        servo_channels[id],
        pulse
    );

    return HAL_OK;
}

/* 获取舵机校准参数 */
Servo_Config_t Servo_Get_Config(Servo_ID_t id)
{
    Servo_Config_t empty_config = {0};

    if (id >= SERVO_COUNT)
    {
        return empty_config;
    }

    return servo_configs[id];
}
