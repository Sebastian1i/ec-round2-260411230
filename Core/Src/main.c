
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "robot_protocol.h"
#include "robot_control.h"
#include "servo_control.h"
#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

#define MPU6050_CALIBRATION_SAMPLES       200U
#define MPU6050_SAMPLE_INTERVAL_MS        10U
#define MPU6050_FAULT_TIMEOUT_MS          1000U
#define MPU6050_INIT_RETRY_INTERVAL_MS    500U

#define COMMUNICATION_TIMEOUT_MS          3000U
#define MOTION_MAX_SPEED_DEG_PER_SEC      30U
#define USER_KEY_GPIO                     GPIOB
#define USER_KEY_PIN                      GPIO_PIN_12
#define USER_KEY_DEBOUNCE_MS              30U

/* 上位机协议控制状态 */
volatile uint8_t robot_mode = 0;
volatile uint8_t emergency_stop = 0;
volatile uint8_t command_timeout = 0;
volatile uint8_t protocol_error = 0;

volatile uint8_t heartbeat_received = 0;
volatile uint8_t heartbeat_sequence = 0;

volatile uint32_t last_heartbeat_tick = 0;
volatile uint32_t last_target_command_tick = 0;

/* 四关节目标角度，单位 0.1° */
volatile int16_t joint_target[4] = {900, 900, 900, 0};

volatile uint16_t target_duration = 0;
volatile uint8_t target_profile = 0;
volatile uint8_t target_command_ready = 0;

/* 四关节当前软件估算角度（非舵机反馈），单位 0.1° */
volatile int16_t joint_current_est[4] = {900, 900, 900, 0};

/* 协议关节顺序：底座(A2)、右肩(A1)、左肩(A3)、夹爪(A4)。 */
static const Servo_ID_t protocol_joint_map[4] =
{
    SERVO_A2, SERVO_A1, SERVO_A3, SERVO_A4
};

/* 状态上报 */
uint32_t last_status_report_tick = 0;

/* 200Hz 运动插补调度 */
volatile uint32_t motion_update_count = 0;
volatile uint32_t motion_update_overrun_count = 0;
volatile uint8_t motion_active = 0;

/* PWM 输出状态 */
volatile uint8_t pwm_started = 0;

/* 舵机单独测试：在 Expressions 中将 servo_test_enable 改为 1 后生效 */
volatile uint8_t servo_test_enable = 0;
volatile uint16_t servo_test_A1_pulse = 1550;  /* A1右肩：1200～1900 us */
volatile uint16_t servo_test_A2_pulse = 1500;  /* A2底座：500～2500 us */
volatile uint16_t servo_test_A3_pulse = 1700;  /* A3左肩：1500～1900 us */
volatile uint16_t servo_test_A4_pulse = 900;   /* A4夹爪：900～1000 us */

int16_t motion_start_angle[4] = {0};
int16_t motion_goal_angle[4] = {0};

uint32_t motion_start_tick = 0;
uint16_t motion_duration_ms = 0;

/* 软件回零状态 */
volatile uint8_t homing_active = 0;
volatile uint8_t boot_homing_pending = 1;

/* MPU6050 */
volatile uint8_t mpu_found_addr = 0;
volatile uint8_t mpu_who_am_i = 0;
volatile uint8_t mpu_init_ok = 0;
volatile uint8_t mpu_data_ready = 0;

volatile uint8_t mpu_raw_data[14] = {0};

volatile int16_t accel_x = 0;
volatile int16_t accel_y = 0;
volatile int16_t accel_z = 0;

volatile int16_t gyro_x = 0;
volatile int16_t gyro_y = 0;
volatile int16_t gyro_z = 0;

volatile int32_t gyro_x_sum = 0;
volatile int32_t gyro_y_sum = 0;
volatile int32_t gyro_z_sum = 0;

volatile int16_t gyro_x_bias = 0;
volatile int16_t gyro_y_bias = 0;
volatile int16_t gyro_z_bias = 0;

volatile uint16_t gyro_calibration_count = 0;
volatile uint8_t gyro_calibration_ok = 0;

volatile float pitch_angle = 0.0f;
volatile float roll_angle = 0.0f;

/* MPU6050 故障处理 */
volatile uint8_t mpu_fault = 0;
volatile uint8_t mpu_safe_state = 0;
volatile uint8_t mpu_motion_permit = 0;
volatile uint8_t mpu_communication_recovered = 0;

volatile uint8_t mpu_fault_timing = 0;
volatile uint32_t mpu_fault_start_tick = 0;

volatile uint8_t mpu_recovery_state = 0;
volatile uint8_t mpu_recovery_count = 0;

uint32_t last_mpu_sample_tick = 0;
uint32_t last_mpu_init_attempt_tick = 0;
uint32_t last_led_toggle_tick = 0;
static uint8_t key_last_raw = 1U;
static uint8_t key_stable_state = 1U;
static uint32_t key_change_tick = 0;

/* 心跳超时状态 */
volatile uint8_t heartbeat_timeout = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);

/* USER CODE BEGIN PFP */
uint8_t MPU6050_Init(void);
void Robot_Update_Motion(void);
void Robot_Send_Status_Report(void);

static void Robot_Stop_PWM(void);
static uint8_t Robot_Start_PWM(void);
static void Robot_Update_Communication_Timeout(void);
static void Robot_Process_Protocol(void);
static void Robot_Update_MPU6050(void);
static void Robot_Update_LED(void);
static void Robot_Update_Key(void);
static void Robot_USART1_Init(void);
static void Robot_USART1_Print(const char *text);
static void Robot_Print_Startup_Info(void);
static void Robot_Start_Motion(uint16_t duration, uint8_t profile);
static uint16_t Robot_Calculate_Max_Speed_Duration(uint8_t profile);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* 停止四路 PWM */
static void Robot_Stop_PWM(void)
{
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);

    pwm_started = 0;
}

/* 启动四路 PWM */
static uint8_t Robot_Start_PWM(void)
{
    Robot_Status_t status = Robot_Get_Status();

    if (!status.initialized || status.fault || status.emergency_stop)
    {
        return 0;
    }

    if (pwm_started)
    {
        return 1;
    }

    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
        goto start_failed;

    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
        goto start_failed;

    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK)
        goto start_failed;

    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4) != HAL_OK)
        goto start_failed;

    pwm_started = 1;
    return 1;

start_failed:

    Robot_Stop_PWM();

    emergency_stop = 1;
    Robot_Emergency_Stop();

    return 0;
}

/* USART1：PA9 TX、PA10 RX，115200 8N1。直接配置寄存器，避免额外引入 HAL UART 模块。 */
static void Robot_USART1_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    /* PA9：复用推挽输出；PA10：浮空输入。 */
    GPIOA->CRH &= ~((0xFU << 4) | (0xFU << 8));
    GPIOA->CRH |=  ((0xBU << 4) | (0x4U << 8));

    USART1->CR1 = 0;
    USART1->BRR = 625U; /* 72MHz / 115200 */
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void Robot_USART1_Print(const char *text)
{
    while (*text != '\0')
    {
        while ((USART1->SR & USART_SR_TXE) == 0U) { }
        USART1->DR = (uint16_t)(uint8_t)(*text++);
    }
    while ((USART1->SR & USART_SR_TC) == 0U) { }
}

static void Robot_Print_Startup_Info(void)
{
    char line[128];
    uint32_t reset_flags = RCC->CSR;
    const char *reason = "UNKNOWN";

    if ((reset_flags & RCC_CSR_PINRSTF) != 0U) reason = "PIN";
    if ((reset_flags & RCC_CSR_PORRSTF) != 0U) reason = "POWER_ON";
    if ((reset_flags & RCC_CSR_SFTRSTF) != 0U) reason = "SOFTWARE";
    if ((reset_flags & RCC_CSR_IWDGRSTF) != 0U) reason = "IWDG";
    if ((reset_flags & RCC_CSR_WWDGRSTF) != 0U) reason = "WWDG";
    if ((reset_flags & RCC_CSR_LPWRRSTF) != 0U) reason = "LOW_POWER";

    (void)snprintf(line, sizeof(line),
                   "STM32_4DOF_RobotArm | SYSCLK=%lu Hz | RESET=%s | CSR=0x%08lX\r\n",
                   (unsigned long)HAL_RCC_GetSysClockFreq(), reason,
                   (unsigned long)reset_flags);
    Robot_USART1_Print(line);
    __HAL_RCC_CLEAR_RESET_FLAGS();
}

/* PB12 外接常开按键：按下接 GND，内部上拉，消抖后翻转 PC13 LED。 */
static void Robot_Update_Key(void)
{
    uint8_t raw = (HAL_GPIO_ReadPin(USER_KEY_GPIO, USER_KEY_PIN) == GPIO_PIN_SET) ? 1U : 0U;
    uint32_t now = HAL_GetTick();

    if (raw != key_last_raw)
    {
        key_last_raw = raw;
        key_change_tick = now;
    }

    if ((now - key_change_tick) >= USER_KEY_DEBOUNCE_MS && raw != key_stable_state)
    {
        key_stable_state = raw;
        if (key_stable_state == 0U)
        {
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }
    }
}

/* MPU6050 初始化 */
uint8_t MPU6050_Init(void)
{
    uint8_t addr_list[2] = {0x68, 0x69};
    uint8_t data = 0;

    mpu_found_addr = 0;
    mpu_who_am_i = 0;
    mpu_init_ok = 0;

    for (uint8_t i = 0; i < 2; i++)
    {
        uint8_t addr = addr_list[i] << 1;

        if (HAL_I2C_IsDeviceReady(&hi2c1, addr, 3, 100) == HAL_OK)
        {
            if (HAL_I2C_Mem_Read(&hi2c1, addr, 0x75,
                                 I2C_MEMADD_SIZE_8BIT,
                                 &data, 1, 100) == HAL_OK)
            {
                if (data == 0x68)
                {
                    mpu_found_addr = addr_list[i];
                    mpu_who_am_i = data;
                    break;
                }
            }
        }
    }

    if (mpu_found_addr == 0)
    {
        return 0;
    }

    data = 0x00;
    if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                          0x6B, I2C_MEMADD_SIZE_8BIT,
                          &data, 1, 100) != HAL_OK)
        return 0;

    HAL_Delay(100);

    data = 0x03;
    if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                          0x1A, I2C_MEMADD_SIZE_8BIT,
                          &data, 1, 100) != HAL_OK)
        return 0;

    data = 0x09;
    if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                          0x19, I2C_MEMADD_SIZE_8BIT,
                          &data, 1, 100) != HAL_OK)
        return 0;

    data = 0x00;
    if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                          0x1B, I2C_MEMADD_SIZE_8BIT,
                          &data, 1, 100) != HAL_OK)
        return 0;

    if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                          0x1C, I2C_MEMADD_SIZE_8BIT,
                          &data, 1, 100) != HAL_OK)
        return 0;

    if (HAL_I2C_Mem_Read(&hi2c1, mpu_found_addr << 1,
                         0x6B, I2C_MEMADD_SIZE_8BIT,
                         &data, 1, 100) != HAL_OK || data != 0x00)
        return 0;

    if (HAL_I2C_Mem_Read(&hi2c1, mpu_found_addr << 1,
                         0x1A, I2C_MEMADD_SIZE_8BIT,
                         &data, 1, 100) != HAL_OK || data != 0x03)
        return 0;

    if (HAL_I2C_Mem_Read(&hi2c1, mpu_found_addr << 1,
                         0x19, I2C_MEMADD_SIZE_8BIT,
                         &data, 1, 100) != HAL_OK || data != 0x09)
        return 0;

    if (HAL_I2C_Mem_Read(&hi2c1, mpu_found_addr << 1,
                         0x1B, I2C_MEMADD_SIZE_8BIT,
                         &data, 1, 100) != HAL_OK || data != 0x00)
        return 0;

    if (HAL_I2C_Mem_Read(&hi2c1, mpu_found_addr << 1,
                         0x1C, I2C_MEMADD_SIZE_8BIT,
                         &data, 1, 100) != HAL_OK || data != 0x00)
        return 0;

    mpu_init_ok = 1;
    return 1;
}

/* 根据最大关节行程和峰值速度计算自动运动时长 */
static uint16_t Robot_Calculate_Max_Speed_Duration(uint8_t profile)
{
    uint32_t max_delta = 0;

    for (uint8_t i = 0; i < 4; i++)
    {
        int32_t delta =
            (int32_t)joint_target[i] -
            (int32_t)joint_current_est[i];

        uint32_t abs_delta =
            (delta >= 0) ? (uint32_t)delta : (uint32_t)(-delta);

        if (abs_delta > max_delta)
        {
            max_delta = abs_delta;
        }
    }

    if (max_delta == 0U)
    {
        return 100U;
    }

    /*
     * 角度单位为 0.1°。
     * 速度宏单位为 °/s，因此乘以 10 转换为 0.1°/s。
     *
     * 梯形曲线峰值速度系数：1.25
     * 五次 S 曲线峰值速度系数：1.875
     *
     * 向上取整，避免计算时长不足。
     */
    uint32_t speed_units =
        (uint32_t)MOTION_MAX_SPEED_DEG_PER_SEC * 10U;

    if (speed_units == 0U)
    {
        return 65535U;
    }

    uint32_t numerator;

    if (profile == 2U)
    {
        numerator = max_delta * 1875U;
    }
    else
    {
        numerator = max_delta * 1250U;
    }

    uint32_t duration =
        (numerator + speed_units - 1U) / speed_units;

    if (duration < 100U)
    {
        duration = 100U;
    }

    if (duration > 65535U)
    {
        duration = 65535U;
    }

    return (uint16_t)duration;
}

/* 设置一组新的四关节运动目标 */
static void Robot_Start_Motion(uint16_t duration, uint8_t profile)
{
    if (profile != 1U && profile != 2U)
    {
        motion_active = 0;
        homing_active = 0;
        return;
    }

    if (!pwm_started ||
        !mpu_motion_permit ||
        emergency_stop ||
        command_timeout ||
        mpu_fault ||
        mpu_safe_state ||
        protocol_error)
    {
        motion_active = 0;
        homing_active = 0;
        return;
    }

    for (uint8_t i = 0; i < 4; i++)
    {
        motion_start_angle[i] = joint_current_est[i];
        motion_goal_angle[i] = joint_target[i];
    }

    /* duration=0 使用当前速度上限计算时长；显式时长也不得突破速度上限。 */
    uint16_t minimum_duration = Robot_Calculate_Max_Speed_Duration(profile);

    if (duration < minimum_duration)
    {
        duration = minimum_duration;
    }

    motion_duration_ms = duration;
    target_profile = profile;
    motion_start_tick = HAL_GetTick();
    motion_active = 1;
}

/* 四关节运动插补 */
void Robot_Update_Motion(void)
{
    if (!pwm_started ||
        !mpu_motion_permit ||
        emergency_stop ||
        command_timeout ||
        mpu_fault ||
        mpu_safe_state ||
        protocol_error ||
        (robot_mode != 0 && robot_mode != 1 && robot_mode != 2))
    {
        motion_active = 0;
        target_command_ready = 0;
        return;
    }

    /*
     * 运动过程中允许接收新的 0x20 目标，但只保留最新一组。
     * 当前轨迹完成后再启动下一段，避免中途重置速度规划造成跳变。
     */
    if (target_command_ready && !motion_active)
    {
        target_command_ready = 0;
        Robot_Start_Motion(target_duration, target_profile);
    }

    if (!motion_active)
    {
        return;
    }

    if (target_profile != 1U && target_profile != 2U)
    {
        motion_active = 0;
        homing_active = 0;
        return;
    }

    uint32_t elapsed = HAL_GetTick() - motion_start_tick;

    if (elapsed >= motion_duration_ms)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            joint_current_est[i] = motion_goal_angle[i];

            if (!Robot_Set_Joint_Angle((Servo_ID_t)i,
                                       joint_current_est[i]))
            {
                motion_active = 0;
                homing_active = 0;
                emergency_stop = 1;
                Robot_Emergency_Stop();
                return;
            }
        }

        motion_active = 0;

        if (homing_active)
        {
            homing_active = 0;
            robot_mode = 0;
            Robot_Set_Mode(ROBOT_MODE_MANUAL);
        }

        return;
    }

    float progress = (float)elapsed / (float)motion_duration_ms;
    float ratio = progress;

    if (target_profile == 1)
    {
        const float accel_time = 0.2f;
        const float peak_velocity = 1.0f / (1.0f - accel_time);

        if (progress < accel_time)
        {
            ratio = 0.5f * peak_velocity *
                    progress * progress / accel_time;
        }
        else if (progress < (1.0f - accel_time))
        {
            ratio = 0.5f * peak_velocity * accel_time +
                    peak_velocity * (progress - accel_time);
        }
        else
        {
            float remaining = 1.0f - progress;

            ratio = 1.0f -
                    0.5f * peak_velocity *
                    remaining * remaining / accel_time;
        }
    }
    else if (target_profile == 2)
    {
        float t2 = progress * progress;
        float t3 = t2 * progress;
        float t4 = t3 * progress;
        float t5 = t4 * progress;

        ratio = 10.0f * t3 - 15.0f * t4 + 6.0f * t5;
    }

    for (uint8_t i = 0; i < 4; i++)
    {
        int32_t start = motion_start_angle[i];
        int32_t diff = (int32_t)motion_goal_angle[i] - start;

        joint_current_est[i] =
            (int16_t)(start + (int32_t)((float)diff * ratio));

        if (!Robot_Set_Joint_Angle((Servo_ID_t)i,
                                   joint_current_est[i]))
        {
            motion_active = 0;
            homing_active = 0;
            emergency_stop = 1;
            Robot_Emergency_Stop();
            return;
        }
    }

}

/* 状态帧上报，20Hz */
void Robot_Send_Status_Report(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - last_status_report_tick) < 50U)
    {
        return;
    }

    uint8_t tx_frame[23] = {0};

    tx_frame[0] = 0xA5;
    tx_frame[1] = 0x10;
    tx_frame[2] = 19;

    for (uint8_t i = 0; i < 4; i++)
    {
        Servo_ID_t servo_id = protocol_joint_map[i];
        uint16_t value = (uint16_t)joint_current_est[servo_id];

        tx_frame[3 + i * 2] = (uint8_t)(value & 0xFF);
        tx_frame[4 + i * 2] = (uint8_t)(value >> 8);
    }

    for (uint8_t i = 0; i < 4; i++)
    {
        Servo_ID_t servo_id = protocol_joint_map[i];
        uint16_t value = (uint16_t)joint_target[servo_id];

        tx_frame[11 + i * 2] = (uint8_t)(value & 0xFF);
        tx_frame[12 + i * 2] = (uint8_t)(value >> 8);
    }

    int32_t pitch = (int32_t)(pitch_angle * 10.0f);

    if (pitch > 32767) pitch = 32767;
    if (pitch < -32768) pitch = -32768;

    uint16_t pitch_value = (uint16_t)((int16_t)pitch);

    tx_frame[19] = (uint8_t)(pitch_value & 0xFF);
    tx_frame[20] = (uint8_t)(pitch_value >> 8);

    uint8_t status = 0;

    if (robot_mode == 1)
        status |= (1U << 0);

    if (homing_active)
        status |= (1U << 1);

    if (mpu_fault || mpu_safe_state ||
        emergency_stop || protocol_error)
        status |= (1U << 2);

    if (motion_active)
        status |= (1U << 3);

    if (mpu_fault || mpu_init_ok == 0)
        status |= (1U << 4);

    if (command_timeout)
        status |= (1U << 5);

    tx_frame[21] = status;
    tx_frame[22] = Protocol_CRC8(tx_frame, 22);

    if (CDC_QueueStatus_FS(tx_frame, sizeof(tx_frame)) == USBD_OK)
    {
        last_status_report_tick = now;
    }
}

/* 检查心跳超时 */
static void Robot_Update_Communication_Timeout(void)
{
    uint32_t now = HAL_GetTick();

    heartbeat_timeout =
        ((now - last_heartbeat_tick) >= COMMUNICATION_TIMEOUT_MS) ? 1U : 0U;

    /* 协议分别监视心跳和目标角指令；任一连续 3 秒缺失均进入保持态。 */
    uint8_t target_timeout =
        ((now - last_target_command_tick) >= COMMUNICATION_TIMEOUT_MS) ? 1U : 0U;

    command_timeout = (heartbeat_timeout || target_timeout) ? 1U : 0U;

    if (command_timeout)
    {
        motion_active = 0;
        target_command_ready = 0;
        homing_active = 0;
        /* 保留 PWM 当前输出，保持机械臂当前位置，不突然卸力。 */
    }
}

/* 处理 USB 协议帧 */
static void Robot_Process_Protocol(void)
{
    uint8_t rx_byte;

    while (CDC_ReadByte(&rx_byte))
    {
        Protocol_ParseByte(rx_byte);

        if (protocol_frame_ready != 1)
        {
            continue;
        }

        uint8_t type = protocol_frame_type;
        uint8_t len = protocol_frame_length;
        uint8_t data[32] = {0};

        for (uint8_t i = 0; i < len; i++)
        {
            data[i] = protocol_frame_payload[i];
        }

        protocol_frame_ready = 0;

        /* 0x20：四关节目标角度 */
        if (type == 0x20 && len == 11)
        {
            uint16_t received_duration =
                (uint16_t)data[8] |
                ((uint16_t)data[9] << 8);

            uint8_t requested_profile = data[10];
            uint8_t profile = requested_profile;
            int16_t raw_angles[4];

            /*
             * 协议 V1.0 的 profile=0 表示阶跃，但任务书 T2 禁止
             * 关节角度阶跃。为兼容上位机枚举，0 映射为梯形规划，
             * 保留平滑运动约束；1=梯形、2=S 曲线。
             */
            if (profile == 0U)
            {
                profile = 1U;
            }

            for (uint8_t i = 0; i < 4; i++)
            {
                raw_angles[i] =
                    (int16_t)((uint16_t)data[i * 2] |
                    ((uint16_t)data[i * 2 + 1] << 8));
            }

            if ((profile == 1U || profile == 2U) &&
                emergency_stop == 0 &&
                mpu_fault == 0 &&
                mpu_safe_state == 0 &&
                protocol_error == 0 &&
                mpu_motion_permit == 1 &&
                pwm_started == 1 &&
                (robot_mode == 0 || robot_mode == 1))
            {
                Robot_Clear_Limit_Flags();

                for (uint8_t i = 0; i < 4; i++)
                {
                    Servo_ID_t servo_id = protocol_joint_map[i];
                    joint_target[servo_id] =
                        Servo_Clamp_Angle(servo_id, raw_angles[i]);
                }

                /*
                 * duration=0 保留给运动启动函数，
                 * 由其统一计算最大速度对应的运动时长。
                 */
                if (received_duration != 0U &&
                    received_duration < 100U)
                {
                    received_duration = 100U;
                }

                target_duration = received_duration;
                target_profile = profile;

                last_target_command_tick = HAL_GetTick();
                command_timeout = heartbeat_timeout;

                target_command_ready = 1;
            }
        }

        /* 0x21：模式切换 */
        else if (type == 0x21 && len == 1)
        {
            uint8_t requested_mode = data[0];

            if (requested_mode == 3)
            {
                if ((mpu_fault == 0 ||
                     mpu_communication_recovered == 1) &&
                    mpu_init_ok == 1 &&
                    gyro_calibration_ok == 1 &&
                    mpu_data_ready == 1)
                {
                    if (Robot_Clear_Fault() == HAL_OK)
                    {
                        emergency_stop = 0;

                        if (Robot_Start_PWM())
                        {
                            mpu_fault = 0;
                            mpu_safe_state = 0;
                            mpu_fault_timing = 0;
                            mpu_fault_start_tick = 0;
                            mpu_communication_recovered = 0;
                            mpu_recovery_count = 0;
                            mpu_motion_permit = 1;

                            heartbeat_timeout = 0;
                            command_timeout = 0;
                            last_heartbeat_tick = HAL_GetTick();
                            last_target_command_tick = last_heartbeat_tick;

                            robot_mode = 0;
                            Robot_Set_Mode(ROBOT_MODE_MANUAL);
                            motion_active = 0;
                            target_command_ready = 0;
                            homing_active = 0;
                        }
                    }
                }
            }
            else if (requested_mode <= 2 &&
                     mpu_fault == 0 &&
                     mpu_safe_state == 0 &&
                     emergency_stop == 0 &&
                     command_timeout == 0 &&
                     mpu_motion_permit == 1 &&
                     pwm_started == 1)
            {
                motion_active = 0;
                target_command_ready = 0;

                if (requested_mode == 2)
                {
                    /*
                     * 软件回零位置：
                     * A1/A2/A3 回到各自 PWM 标定中值；
                     * A4 夹爪回到已标定最小值。
                     * 这是按 PWM 标定值执行的软件参考位置，
                     * 不代表传感器确认的机械绝对零位。
                     */
                    const int16_t home_angle[SERVO_COUNT] =
                    {
                        900, 900, 900, 0
                    };

                    for (uint8_t i = 0; i < SERVO_COUNT; i++)
                    {
                        joint_target[i] =
                            Servo_Clamp_Angle((Servo_ID_t)i,
                                              home_angle[i]);
                    }

                    if (Robot_Set_Mode(ROBOT_MODE_AUTO) == HAL_OK)
                    {
                        robot_mode = 2;
                        homing_active = 1;
                        Robot_Start_Motion(2000U, 2U);
                    }
                }
                else
                {
                    Robot_Mode_t mode = (requested_mode == 0U) ?
                                        ROBOT_MODE_MANUAL : ROBOT_MODE_AUTO;

                    if (Robot_Set_Mode(mode) == HAL_OK)
                    {
                        robot_mode = requested_mode;
                        homing_active = 0;
                    }
                }
            }
        }

        /* 0x22：急停 */
        else if (type == 0x22 && len == 1 && data[0] == 1)
        {
            emergency_stop = 1;
            motion_active = 0;
            target_command_ready = 0;
            homing_active = 0;
            mpu_motion_permit = 0;

            Robot_Emergency_Stop();
            Robot_Stop_PWM();
        }

        /* 0x23：心跳 */
        else if (type == 0x23 && len == 1)
        {
            heartbeat_sequence = data[0];
            heartbeat_received = 1;
            last_heartbeat_tick = HAL_GetTick();
            heartbeat_timeout = 0;

            uint8_t hb_response[5] =
            {
                0xA5,
                0x23,
                0x01,
                heartbeat_sequence,
                0x00
            };

            hb_response[4] = Protocol_CRC8(hb_response, 4);
            CDC_Transmit_FS(hb_response, sizeof(hb_response));
        }

        /* 0x24：固件版本查询 */
        else if (type == 0x24 && len == 2)
        {
            uint8_t tx_frame[6] =
            {
                0xA5,
                0x24,
                0x02,
                0x01,
                0x00,
                0x00
            };

            tx_frame[5] = Protocol_CRC8(tx_frame, 5);
            CDC_Transmit_FS(tx_frame, sizeof(tx_frame));
        }
    }
}

/* MPU6050 数据读取、零偏校准与故障恢复 */
static void Robot_Update_MPU6050(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - last_mpu_sample_tick) < MPU6050_SAMPLE_INTERVAL_MS)
    {
        return;
    }

    last_mpu_sample_tick = now;

    if (mpu_init_ok == 0)
    {
        if (mpu_recovery_state == 0 &&
            (now - last_mpu_init_attempt_tick) >=
            MPU6050_INIT_RETRY_INTERVAL_MS)
        {
            last_mpu_init_attempt_tick = now;

            if (MPU6050_Init())
            {
                gyro_calibration_count = 0;
                gyro_x_sum = 0;
                gyro_y_sum = 0;
                gyro_z_sum = 0;
                gyro_calibration_ok = 0;
                mpu_recovery_state = 1;
            }
        }

        return;
    }

    if (HAL_I2C_Mem_Read(&hi2c1,
                         mpu_found_addr << 1,
                         0x3B,
                         I2C_MEMADD_SIZE_8BIT,
                         (uint8_t *)mpu_raw_data,
                         14,
                         10) != HAL_OK)
    {
        mpu_data_ready = 0;
        mpu_recovery_count = 0;
        mpu_communication_recovered = 0;

        if (mpu_fault_timing == 0)
        {
            mpu_fault_start_tick = now;
            mpu_fault_timing = 1;
        }

        if ((now - mpu_fault_start_tick) >=
            MPU6050_FAULT_TIMEOUT_MS)
        {
            mpu_fault = 1;
            mpu_safe_state = 1;
            mpu_motion_permit = 0;

            motion_active = 0;
            target_command_ready = 0;
            homing_active = 0;

            Robot_Report_Fault();
            Robot_Stop_PWM();
        }

        return;
    }

    mpu_data_ready = 1;
    mpu_fault_timing = 0;
    mpu_fault_start_tick = 0;

    int16_t ax_raw =
        (int16_t)((uint16_t)mpu_raw_data[0] << 8 |
                  mpu_raw_data[1]);

    int16_t ay_raw =
        (int16_t)((uint16_t)mpu_raw_data[2] << 8 |
                  mpu_raw_data[3]);

    int16_t az_raw =
        (int16_t)((uint16_t)mpu_raw_data[4] << 8 |
                  mpu_raw_data[5]);

    int16_t gx_raw =
        (int16_t)((uint16_t)mpu_raw_data[8] << 8 |
                  mpu_raw_data[9]);

    int16_t gy_raw =
        (int16_t)((uint16_t)mpu_raw_data[10] << 8 |
                  mpu_raw_data[11]);

    int16_t gz_raw =
        (int16_t)((uint16_t)mpu_raw_data[12] << 8 |
                  mpu_raw_data[13]);

    accel_x = ax_raw;
    accel_y = ay_raw;
    accel_z = az_raw;

    /* 陀螺仪静止零偏校准 */
    if (gyro_calibration_ok == 0)
    {
        gyro_x_sum += gx_raw;
        gyro_y_sum += gy_raw;
        gyro_z_sum += gz_raw;

        gyro_calibration_count++;

        if (gyro_calibration_count >= MPU6050_CALIBRATION_SAMPLES)
        {
            gyro_x_bias =
                (int16_t)(gyro_x_sum / MPU6050_CALIBRATION_SAMPLES);

            gyro_y_bias =
                (int16_t)(gyro_y_sum / MPU6050_CALIBRATION_SAMPLES);

            gyro_z_bias =
                (int16_t)(gyro_z_sum / MPU6050_CALIBRATION_SAMPLES);

            gyro_calibration_ok = 1;
            gyro_calibration_count = 0;

            if (mpu_fault == 0)
            {
                mpu_motion_permit = 1;
            }
        }
    }

    gyro_x = gx_raw - gyro_x_bias;
    gyro_y = gy_raw - gyro_y_bias;
    gyro_z = gz_raw - gyro_z_bias;

    /* 加速度计水平零点修正 */
    float ax = (float)accel_x - 850.0f;
    float ay = (float)accel_y - 225.0f;
    float az = (float)accel_z;

    pitch_angle =
        atan2f(-ax, sqrtf(ay * ay + az * az)) *
        180.0f / 3.1415926f;

    roll_angle =
        atan2f(ay, az) *
        180.0f / 3.1415926f;

    /* 故障后连续成功读取，用于恢复确认 */
    if (mpu_fault)
    {
        if (mpu_recovery_count < 10U)
        {
            mpu_recovery_count++;
        }

        if (mpu_recovery_count >= 10U &&
            gyro_calibration_ok == 1)
        {
            mpu_communication_recovered = 1;
        }
    }
}

/* PC13 LED 每秒闪烁一次 */
static void Robot_Update_LED(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - last_led_toggle_tick) >= 500U)
    {
        last_led_toggle_tick = now;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    Robot_USART1_Init();
    Robot_Print_Startup_Info();
    MX_TIM2_Init();
    MX_I2C1_Init();
    MX_USB_DEVICE_Init();
    MX_TIM3_Init();

    Robot_Control_Init();
    Robot_Set_Mode(ROBOT_MODE_MANUAL);

    /* 软件估算位置与上电标定脉宽保持一致。 */
    joint_current_est[0] = 900;
    joint_current_est[1] = 900;
    joint_current_est[2] = 900;
    joint_current_est[3] = 0;

    joint_target[0] = 900;
    joint_target[1] = 900;
    joint_target[2] = 900;
    joint_target[3] = 0;

    uint32_t now = HAL_GetTick();

    last_heartbeat_tick = now;
    last_target_command_tick = now;
    last_status_report_tick = now;
    last_mpu_sample_tick = now;
    last_mpu_init_attempt_tick = now;
    last_led_toggle_tick = now;

    /* MPU6050 初始化 */
    if (MPU6050_Init())
    {
        mpu_recovery_state = 1;
    }
    else
    {
        mpu_fault = 1;
        mpu_safe_state = 1;
        mpu_motion_permit = 0;
        mpu_fault_timing = 1;
        mpu_fault_start_tick = HAL_GetTick();
    }

    /* 200Hz 插补定时器 */
    if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
    {
        Robot_Report_Fault();
        Error_Handler();
    }

    while (1)
    {
        Robot_Update_LED();
        Robot_Update_Key();

        Robot_Process_Protocol();

        Robot_Update_Communication_Timeout();

        /*
         * 原子读取并清空定时器中断计数。
         * 如果主循环处理不及时，累计的节拍不会被单比特标志覆盖。
         *
         * 运动插补仍根据 HAL_GetTick() 计算实际经过时间，
         * 因此积压时只执行一次最新位置更新，不连续重复写入旧位置。
         */
        uint32_t pending_updates;

        __disable_irq();
        pending_updates = motion_update_count;
        motion_update_count = 0;
        __enable_irq();

        if (pending_updates > 0U && servo_test_enable == 0U)
        {
            if (pending_updates > 1U)
            {
                uint32_t missed = pending_updates - 1U;

                if (UINT32_MAX - motion_update_overrun_count < missed)
                {
                    motion_update_overrun_count = UINT32_MAX;
                }
                else
                {
                    motion_update_overrun_count += missed;
                }
            }

            Robot_Update_Motion();
        }

        Robot_Update_MPU6050();

        /*
         * 舵机单独测试区：在 Expressions 中修改四个 pulse 变量。
         * A1 1200～1900；A2 500～2500；A3 1500～1900；A4 900～1000 us。
         * servo_test_enable=1 时手动脉宽覆盖运动控制输出；设回0恢复正常控制。
         * Servo_Set_Pulse 会拒绝超出各关节标定范围的数值。
         */
        if (servo_test_enable == 1U && pwm_started == 1U)
        {
            motion_active = 0;
            target_command_ready = 0;

            Servo_Set_Pulse(SERVO_A1, servo_test_A1_pulse);
            Servo_Set_Pulse(SERVO_A2, servo_test_A2_pulse);
            Servo_Set_Pulse(SERVO_A3, servo_test_A3_pulse);
            Servo_Set_Pulse(SERVO_A4, servo_test_A4_pulse);
        }

        /*
         * 正常启动时，等待 MPU6050 初始化和陀螺仪校准完成，
         * 再启动四路 PWM。
         */
        Robot_Status_t robot_status = Robot_Get_Status();

        if (robot_status.initialized == 1 &&
            robot_status.fault == 0 &&
            mpu_init_ok == 1 &&
            gyro_calibration_ok == 1 &&
            mpu_fault == 0 &&
            mpu_safe_state == 0 &&
            emergency_stop == 0 &&
            pwm_started == 0)
        {
            if (Robot_Start_PWM() && boot_homing_pending)
            {
                const int16_t home_angle[SERVO_COUNT] =
                {
                    900, 900, 900, 0
                };

                for (uint8_t i = 0; i < SERVO_COUNT; i++)
                {
                    joint_target[i] =
                        Servo_Clamp_Angle((Servo_ID_t)i, home_angle[i]);
                }

                if (Robot_Set_Mode(ROBOT_MODE_AUTO) == HAL_OK)
                {
                    robot_mode = 2;
                    homing_active = 1;
                    last_heartbeat_tick = HAL_GetTick();
                    last_target_command_tick = last_heartbeat_tick;
                    heartbeat_timeout = 0;
                    command_timeout = 0;
                    Robot_Start_Motion(2000U, 2U);
                    boot_homing_pending = 0;
                }
            }
        }

        Robot_Send_Status_Report();

        CDC_Tx_Service_FS();
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct,
                            FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }

    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
    PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;

    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 71;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 19999;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

    if (HAL_TIM_ConfigClockSource(&htim2,
                                  &sClockSourceConfig) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(&htim2,
                                               &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC,
                                  TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC,
                                  TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC,
                                  TIM_CHANNEL_3) != HAL_OK)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC,
                                  TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_TIM_MspPostInit(&htim2);
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 7199;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 49;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
    {
        Error_Handler();
    }

    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

    if (HAL_TIM_ConfigClockSource(&htim3,
                                  &sClockSourceConfig) != HAL_OK)
    {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(&htim3,
                                               &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = USER_KEY_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(USER_KEY_GPIO, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        if (motion_update_count < UINT32_MAX)
        {
            motion_update_count++;
        }
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
