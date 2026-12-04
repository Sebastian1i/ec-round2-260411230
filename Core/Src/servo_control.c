#include "servo_control.h"
#include <string.h>

extern TIM_HandleTypeDef htim2;

static const uint32_t servo_channels[SERVO_COUNT] =
{
    TIM_CHANNEL_1,
    TIM_CHANNEL_2,
    TIM_CHANNEL_3,
    TIM_CHANNEL_4
};

static Servo_Config_t servo_configs[SERVO_COUNT] = {0};
static Servo_Angle_Config_t angle_configs[SERVO_COUNT] = {0};
static uint8_t angle_config_valid[SERVO_COUNT] = {0};

/* 软件限位记录：bit0～bit3 对应 A1～A4 */
static uint8_t servo_limit_flags = 0;

void Servo_Control_Init(void)
{
    memset(servo_configs, 0, sizeof(servo_configs));
    memset(angle_configs, 0, sizeof(angle_configs));
    memset(angle_config_valid, 0, sizeof(angle_config_valid));

    servo_limit_flags = 0;
}

HAL_StatusTypeDef Servo_Set_Config(Servo_ID_t id, Servo_Config_t config)
{
    if (id >= SERVO_COUNT)
    {
        return HAL_ERROR;
    }

    if (config.min_pulse < 500 ||
        config.max_pulse > 2500 ||
        config.min_pulse >= config.max_pulse)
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

HAL_StatusTypeDef Servo_Set_Pulse(Servo_ID_t id, uint16_t pulse)
{
    if (id >= SERVO_COUNT)
    {
        return HAL_ERROR;
    }

    if (servo_configs[id].max_pulse == 0)
    {
        return HAL_ERROR;
    }

    if (pulse < servo_configs[id].min_pulse ||
        pulse > servo_configs[id].max_pulse ||
        pulse < 500 ||
        pulse > 2500)
    {
        return HAL_ERROR;
    }

    __HAL_TIM_SET_COMPARE(&htim2, servo_channels[id], pulse);

    return HAL_OK;
}

Servo_Config_t Servo_Get_Config(Servo_ID_t id)
{
    Servo_Config_t empty_config = {0};

    if (id >= SERVO_COUNT)
    {
        return empty_config;
    }

    return servo_configs[id];
}

uint8_t Servo_Set_Angle_Config(
    Servo_ID_t id,
    Servo_Angle_Config_t config)
{
    if (id >= SERVO_COUNT)
    {
        return 0;
    }

    if (config.min_angle >= config.max_angle ||
        config.min_pulse >= config.max_pulse)
    {
        return 0;
    }

    if (config.min_pulse < 500 ||
        config.max_pulse > 2500)
    {
        return 0;
    }

    if (config.reverse > 1)
    {
        return 0;
    }

    angle_configs[id] = config;
    angle_config_valid[id] = 1;

    servo_configs[id].min_pulse = config.min_pulse;
    servo_configs[id].max_pulse = config.max_pulse;
    servo_configs[id].center_pulse =
        (uint16_t)((config.min_pulse + config.max_pulse) / 2);

    return 1;
}

/* 按软件限位约束目标角度，并记录越界关节 */
int16_t Servo_Clamp_Angle(Servo_ID_t id, int16_t angle)
{
    Servo_Angle_Config_t *config;

    if (id >= SERVO_COUNT || !angle_config_valid[id])
    {
        return angle;
    }

    config = &angle_configs[id];

    if (angle < config->min_angle)
    {
        angle = config->min_angle;
        servo_limit_flags |= (uint8_t)(1U << id);
    }

    if (angle > config->max_angle)
    {
        angle = config->max_angle;
        servo_limit_flags |= (uint8_t)(1U << id);
    }

    return angle;
}

/* 根据角度配置计算脉宽并输出 */
uint8_t Servo_Set_Angle(Servo_ID_t id, int16_t angle)
{
    Servo_Angle_Config_t *config;
    int32_t pulse;
    int32_t angle_range;
    int32_t pulse_range;

    if (id >= SERVO_COUNT || !angle_config_valid[id])
    {
        return 0;
    }

    config = &angle_configs[id];

    angle = Servo_Clamp_Angle(id, angle);

    angle_range = (int32_t)config->max_angle -
                  (int32_t)config->min_angle;

    pulse_range = (int32_t)config->max_pulse -
                  (int32_t)config->min_pulse;

    if (angle_range <= 0 || pulse_range <= 0)
    {
        return 0;
    }

    if (config->reverse)
    {
        pulse = (int32_t)config->max_pulse -
                ((int32_t)(angle - config->min_angle) *
                 pulse_range / angle_range);
    }
    else
    {
        pulse = (int32_t)config->min_pulse +
                ((int32_t)(angle - config->min_angle) *
                 pulse_range / angle_range);
    }

    if (pulse < config->min_pulse ||
        pulse > config->max_pulse ||
        pulse < 500 ||
        pulse > 2500)
    {
        return 0;
    }

    return Servo_Set_Pulse(id, (uint16_t)pulse) == HAL_OK;
}

/* 获取限位记录 */
uint8_t Servo_Get_Limit_Flags(void)
{
    return servo_limit_flags;
}

/* 清除全部限位记录 */
void Servo_Clear_Limit_Flags(void)
{
    servo_limit_flags = 0;
}
