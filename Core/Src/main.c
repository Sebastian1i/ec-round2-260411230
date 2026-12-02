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
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "robot_protocol.h"
#include "robot_control.h"
#include "servo_control.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

// 上位机协议控制状态
volatile uint8_t robot_mode = 0;
volatile uint8_t emergency_stop = 0;
volatile uint8_t command_timeout = 0;
volatile uint8_t protocol_error = 0;
volatile uint32_t last_heartbeat_tick = 0;
volatile uint8_t heartbeat_received = 0;
volatile uint8_t heartbeat_sequence = 0;
volatile uint32_t last_communication_tick = 0;
// 0x20：四关节目标角度缓存，单位0.1°
volatile int16_t joint_target[4] = {0};

// 目标运动参数
volatile uint16_t target_duration = 0;
volatile uint8_t target_profile = 0;
volatile uint8_t target_command_ready = 0;
// 0x10：当前关节角度的软件估算值，单位0.1°
volatile int16_t joint_current_est[4] = {0};

// 状态上报周期控制
uint32_t last_status_report_tick = 0;
// 运动插补更新节拍
volatile uint8_t motion_update_flag = 0;
// 运动执行状态（当前为软件模拟，不输出PWM）
volatile uint8_t motion_active = 0;

int16_t motion_start_angle[4] = {0};
int16_t motion_goal_angle[4] = {0};

uint32_t motion_start_tick = 0;
uint16_t motion_duration_ms = 0;

volatile uint8_t mpu_found_addr = 0;
volatile uint8_t mpu_who_am_i = 0;
volatile uint8_t mpu_read_ok = 0;
volatile uint8_t mpu_data_ready = 0;

volatile int16_t accel_x = 0;
volatile int16_t accel_y = 0;
volatile int16_t accel_z = 0;

volatile int16_t gyro_x = 0;
volatile int16_t gyro_y = 0;
volatile int16_t gyro_z = 0;
volatile uint8_t mpu_init_ok = 0;
volatile uint8_t mpu_raw_data[14] = {0};
// MPU6050 陀螺仪零偏校准
volatile int32_t gyro_x_sum = 0;
volatile int32_t gyro_y_sum = 0;
volatile int32_t gyro_z_sum = 0;

volatile int16_t gyro_x_bias = 0;
volatile int16_t gyro_y_bias = 0;
volatile int16_t gyro_z_bias = 0;

volatile uint8_t gyro_calibration_ok = 0;
volatile uint16_t gyro_calibration_count = 0;
// MPU6050 静态倾角
volatile float pitch_angle = 0.0f;
volatile float roll_angle = 0.0f;

// MPU6050 I2C 故障检测与安全状态
volatile uint8_t mpu_fault = 0;
volatile uint32_t mpu_fault_start_tick = 0;
volatile uint8_t mpu_fault_timing = 0;
volatile uint8_t mpu_recovery_count = 0;
volatile uint8_t mpu_safe_state = 0;
volatile uint8_t mpu_communication_recovered = 0;
volatile uint8_t mpu_motion_permit = 0;
volatile uint8_t mpu_recovery_state = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
uint8_t CDC_ReadByte(uint8_t *data);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

uint8_t MPU6050_Init(void)
{
    uint8_t addr_list[2] = {0x68, 0x69};
    uint8_t data = 0;
    uint8_t addr = 0;

    // 清除旧的初始化状态
    mpu_found_addr = 0;
    mpu_who_am_i = 0;
    mpu_read_ok = 0;
    mpu_init_ok = 0;

    // 第一步：搜索设备并检查身份
    for (uint8_t i = 0; i < 2; i++)
    {
        addr = addr_list[i] << 1;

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
                    mpu_read_ok = 1;
                    break;
                }
            }
        }
    }

    if (mpu_read_ok == 0)
    {
        return 0;
    }

    // 第二步：配置 MPU6050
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

    // 第三步：读回寄存器，验证配置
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
// CRC8：多项式0x07，初始值0x00


// USB协议逐字节解析，支持跨USB数据包
// 发送0x10机械臂状态报告
// 软件运动执行：按指定时间插值更新四个关节的角度估算值

void Robot_Update_Motion(void)
{
    // 安全保护
    if (emergency_stop ||
        command_timeout ||
        mpu_fault ||
        mpu_safe_state ||
        protocol_error ||
		robot_mode > 1)
    {
        motion_active = 0;
        target_command_ready = 0;
        return;
    }

    // 收到新的目标指令
    if (target_command_ready)
    {
        target_command_ready = 0;

        for (uint8_t i = 0; i < 4; i++)
        {
            motion_start_angle[i] = joint_current_est[i];
            motion_goal_angle[i] = joint_target[i];
        }

        motion_duration_ms = target_duration;

        if (motion_duration_ms == 0)
        {
            motion_duration_ms = 1;
        }

        motion_start_tick = HAL_GetTick();
        motion_active = 1;
    }

    if (!motion_active)
        return;

    uint32_t elapsed = HAL_GetTick() - motion_start_tick;

    // 运动完成
    if (elapsed >= motion_duration_ms)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            joint_current_est[i] = motion_goal_angle[i];

            if (!Robot_Set_Joint_Angle((Servo_ID_t)i,
                                       joint_current_est[i]))
            {
            	motion_active = 0;
            	target_command_ready = 0;
            	emergency_stop = 1;

            	Robot_Report_Fault();
            	Robot_Emergency_Stop();

            	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
            	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
            	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
            	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);

            	return;
            }
        }

        motion_active = 0;
        return;
    }

    // 计算运动进度
    // 计算运动进度
    float progress = (float)elapsed / motion_duration_ms;
    float ratio = progress;

    // 根据协议选择运动曲线
    if (target_profile == 0)
    {
        // 阶跃：直接到达目标位置
        ratio = 1.0f;
    }
    else if (target_profile == 1)
    {
        // 梯形速度曲线：20%加速、60%匀速、20%减速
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
        // 五次 S 曲线：平滑加速和减速
        float t2 = progress * progress;
        float t3 = t2 * progress;
        float t4 = t3 * progress;
        float t5 = t4 * progress;

        ratio = 10.0f * t3 - 15.0f * t4 + 6.0f * t5;
    }

    // 更新四路关节角度
    for (uint8_t i = 0; i < 4; i++)
    {
        int32_t start = motion_start_angle[i];
        int32_t diff = (int32_t)motion_goal_angle[i] - start;

        joint_current_est[i] =
            (int16_t)(start + (int32_t)(diff * ratio));

        if (!Robot_Set_Joint_Angle((Servo_ID_t)i,
                                   joint_current_est[i]))
        {
        	motion_active = 0;
        	target_command_ready = 0;
        	emergency_stop = 1;

        	Robot_Report_Fault();
        	Robot_Emergency_Stop();

        	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
        	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
        	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
        	HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);

        	return;
        }
    }
    // 阶跃模式已经直接到达目标，立即结束运动
    if (target_profile == 0)
    {
        motion_active = 0;
    }
}

void Robot_Send_Status_Report(void)
{
    uint32_t now = HAL_GetTick();

    // 每50ms上报一次，即20Hz
    if ((now - last_status_report_tick) < 50U)
        return;

    uint8_t tx_frame[23] = {0};

    tx_frame[0] = 0xA5;
    tx_frame[1] = 0x10;
    tx_frame[2] = 19;

    // 四路当前角度估算值，小端序
    for (uint8_t i = 0; i < 4; i++)
    {
        uint16_t value = (uint16_t)joint_current_est[i];

        tx_frame[3 + i * 2] = (uint8_t)(value & 0xFF);
        tx_frame[4 + i * 2] = (uint8_t)(value >> 8);
    }

    // 四路目标角度，小端序
    for (uint8_t i = 0; i < 4; i++)
    {
        uint16_t value = (uint16_t)joint_target[i];

        tx_frame[11 + i * 2] = (uint8_t)(value & 0xFF);
        tx_frame[12 + i * 2] = (uint8_t)(value >> 8);
    }

    // MPU6050俯仰角，单位0.1°
    int32_t pitch = (int32_t)(pitch_angle * 10.0f);

    if (pitch > 32767) pitch = 32767;
    if (pitch < -32768) pitch = -32768;

    uint16_t pitch_value = (uint16_t)((int16_t)pitch);

    tx_frame[19] = (uint8_t)(pitch_value & 0xFF);
    tx_frame[20] = (uint8_t)(pitch_value >> 8);

    // 状态标志位
    uint8_t status = 0;

    // bit0：自动模式
    if (robot_mode == 1)
        status |= (1U << 0);
    // bit1：回零模式，当前版本暂未实现

    // bit2：故障
    if (mpu_fault || mpu_safe_state || emergency_stop || protocol_error)
        status |= (1U << 2);

    // bit3：运动中
    if (motion_active)
        status |= (1U << 3);
    // bit4：I2C传感器失效
    if (mpu_fault || mpu_init_ok == 0)
        status |= (1U << 4);

    // bit5：指令超时
    if (command_timeout)
        status |= (1U << 5);

    tx_frame[21] = status;

    // CRC8校验
    tx_frame[22] = Protocol_CRC8(tx_frame, 22);

    // USB发送成功后更新发送时间
    if (CDC_QueueStatus_FS(tx_frame, sizeof(tx_frame)) == USBD_OK)
    {
        last_status_report_tick = now;
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();
  last_communication_tick = HAL_GetTick();
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_I2C1_Init();
  MX_USB_DEVICE_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  Robot_Control_Init();

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
  // MPU6050 上电初始化与自检
  MPU6050_Init();
  // A4 暂不启动，等待夹爪行程标定完成
  if (mpu_init_ok == 0)
  {
      mpu_fault = 1;
      Robot_Report_Fault();

      mpu_safe_state = 1;
      mpu_data_ready = 0;
      mpu_motion_permit = 0;
      mpu_recovery_state = 2;

      // 确保四路PWM均停止
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);
  }
  /* USER CODE END 2 */
  HAL_TIM_Base_Start_IT(&htim3);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  // USB CDC接收数据，逐字节送入协议解析器

	    // USB CDC接收数据，逐字节送入协议解析器
	    uint8_t rx_byte;

	    while (CDC_ReadByte(&rx_byte))
	    {
	        Protocol_ParseByte(rx_byte);

	        // 处理已经通过CRC校验的完整协议帧
	        if (protocol_frame_ready == 1)
	        {
	            uint8_t type = protocol_frame_type;
	            uint8_t len = protocol_frame_length;
	            uint8_t data[32];

	            for (uint8_t j = 0; j < len; j++)
	            {
	                data[j] = protocol_frame_payload[j];
	            }

	            protocol_frame_ready = 0;



	            // 0x20：四关节目标角度
	            if (type == 0x20 && len == 11)
	            {
	                uint8_t profile = data[10];

	                uint16_t received_duration =
	                    (uint16_t)((uint16_t)data[8] |
	                    ((uint16_t)data[9] << 8));

	                int16_t raw_angles[4];

	                // 先解析原始角度，不修改限位标志
	                for (uint8_t j = 0; j < 4; j++)
	                {
	                    raw_angles[j] =
	                        (int16_t)((uint16_t)data[j * 2] |
	                        ((uint16_t)data[j * 2 + 1] << 8));
	                }

	                // 检查指令参数和当前运行状态
	                if (received_duration >= 100 &&
	                    received_duration <= 10000 &&
	                    profile <= 2 &&
	                    emergency_stop == 0 &&
	                    mpu_fault == 0 &&
	                    mpu_safe_state == 0 &&
	                    protocol_error == 0 &&
	                    motion_active == 0 &&
	                    target_command_ready == 0 &&
	                    (robot_mode == 0 || robot_mode == 1))
	                {
	                    // 新的有效目标指令开始，清除上一次限位记录
	                    Robot_Clear_Limit_Flags();

	                    // 对四路目标角度执行软件限位
	                    for (uint8_t j = 0; j < 4; j++)
	                    {
	                        joint_target[j] =
	                            Servo_Clamp_Angle((Servo_ID_t)j, raw_angles[j]);
	                    }

	                    target_duration = received_duration;
	                    target_profile = profile;

	                    last_communication_tick = HAL_GetTick();
	                    command_timeout = 0;
	                    target_command_ready = 1;
	                }
	            }


	            // 0x21：模式切换
	            if (type == 0x21 && len == 1)
	            {
	                if (data[0] <= 3)
	                {
	                    if (data[0] == 3)
	                    {
	                        // 故障恢复条件检查
	                        if ((mpu_fault == 0 || mpu_communication_recovered == 1) &&
	                            mpu_init_ok == 1 &&
	                            gyro_calibration_ok == 1 &&
	                            mpu_data_ready == 1 &&
	                            Robot_Clear_Fault() == HAL_OK)
	                        {
	                        	{
	                        	    HAL_StatusTypeDef pwm_status = HAL_OK;

	                        	    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
	                        	        pwm_status = HAL_ERROR;

	                        	    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK)
	                        	        pwm_status = HAL_ERROR;

	                        	    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK)
	                        	        pwm_status = HAL_ERROR;

	                        	    if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4) != HAL_OK)
	                        	        pwm_status = HAL_ERROR;

	                        	    if (pwm_status == HAL_OK)
	                        	    {
	                        	        mpu_fault = 0;
	                        	        mpu_safe_state = 0;
	                        	        mpu_fault_timing = 0;
	                        	        mpu_fault_start_tick = 0;
	                        	        mpu_communication_recovered = 0;
	                        	        mpu_recovery_count = 0;
	                        	        command_timeout = 0;
	                        	        heartbeat_received = 0;
	                        	        last_heartbeat_tick = HAL_GetTick();

	                        	        robot_mode = 0;
	                        	        emergency_stop = 0;
	                        	        motion_active = 0;
	                        	        target_command_ready = 0;
	                        	    }
	                        	    else
	                        	    {
	                        	        HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
	                        	        HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
	                        	        HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
	                        	        HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);

	                        	        emergency_stop = 1;
	                        	        robot_mode = 0;
	                        	        motion_active = 0;
	                        	        target_command_ready = 0;

	                        	        Robot_Report_Fault();
	                        	        Robot_Emergency_Stop();
	                        	    }
	                        	}
	                        }
	                    }
	                    else if (mpu_fault == 0 &&
	                             mpu_safe_state == 0 &&
	                             emergency_stop == 0)
	                    {
	                        robot_mode = data[0];
	                        motion_active = 0;
	                        target_command_ready = 0;
	                    }
	                }
	            }

	            // 0x22：急停
	            else if (type == 0x22 && len == 1 && data[0] == 1)
	            {
	                emergency_stop = 1;
	                Robot_Emergency_Stop();
	                mpu_motion_permit = 0;
	                motion_active = 0;
	                target_command_ready = 0;

	                HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
	                HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
	                HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
	                HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);
	            }

	            // 0x23：接收上位机心跳
	            else if (type == 0x23 && len == 1)
	            {
	            	heartbeat_sequence = data[0];
	            	heartbeat_received = 1;
	            	last_heartbeat_tick = HAL_GetTick();
	            	last_communication_tick = HAL_GetTick();
	            	command_timeout = 0;

	                uint8_t hb_response[5] = {
	                    0xA5,
	                    0x23,
	                    0x01,
	                    heartbeat_sequence,
	                    0x00
	                };

	                hb_response[4] = Protocol_CRC8(hb_response, 4);
	                CDC_Transmit_FS(hb_response, 5);
	            }

	            // 0x24：固件版本查询
	            else if (type == 0x24 && len == 2)
	            {
	                uint8_t tx_frame[6];

	                tx_frame[0] = 0xA5;
	                tx_frame[1] = 0x24;
	                tx_frame[2] = 0x02;
	                tx_frame[3] = 0x01;
	                tx_frame[4] = 0x00;
	                tx_frame[5] = Protocol_CRC8(tx_frame, 5);

	                CDC_Transmit_FS(tx_frame, 6);
	            }
	        }
	    }

	    // 通信超时检测：3秒内没有收到有效目标指令或心跳
	    if ((HAL_GetTick() - last_communication_tick) >= 3000U &&
	        command_timeout == 0)
	    {
	        command_timeout = 1;
	        motion_active = 0;
	        target_command_ready = 0;
	    }

	    // 每5ms更新一次运动插补，目标频率200Hz
	    if (motion_update_flag)
	    {
	        motion_update_flag = 0;
	        Robot_Update_Motion();
	    }
	  // 周期性向上位机发送机械臂状态
	  Robot_Send_Status_Report();
	  CDC_Tx_Service_FS();
	  // MPU6050 通信恢复处理
	  if (mpu_recovery_state == 1)
	  {
	      // 暂停正常数据读取
	      mpu_data_ready = 0;
	      gyro_calibration_ok = 0;
	      gyro_calibration_count = 0;
	      mpu_init_ok = 0;
	      mpu_communication_recovered = 0;
	      mpu_motion_permit = 0;
	      mpu_recovery_count = 0;

	      // 清空旧的零偏数据
	      gyro_x_sum = 0;
	      gyro_y_sum = 0;
	      gyro_z_sum = 0;

	      // 进入重新初始化阶段
	      mpu_recovery_state = 2;
	  }

	  if (mpu_recovery_state == 2)
	  {
	      // 重新初始化 MPU6050
		  if (MPU6050_Init() == 1)
		  {
		      // 初始化成功，允许重新进行零偏校准
		      gyro_calibration_ok = 0;
		      gyro_calibration_count = 0;
		      mpu_recovery_count = 0;
		      mpu_recovery_state = 3;
		  }
	  }

	  // MPU6050 陀螺仪非阻塞零偏校准
	  if (gyro_calibration_ok == 0 && mpu_init_ok == 1)
	  {
	      // 第一次采样前清空累计值
	      if (gyro_calibration_count == 0)
	      {
	          gyro_x_sum = 0;
	          gyro_y_sum = 0;
	          gyro_z_sum = 0;
	      }

	      // 每轮主循环只采集一组数据
	      if (HAL_I2C_Mem_Read(&hi2c1,
	                           mpu_found_addr << 1,
	                           0x3B,
	                           I2C_MEMADD_SIZE_8BIT,
	                           (uint8_t *)mpu_raw_data,
	                           14,
	                           10) == HAL_OK)
	      {if (mpu_fault == 0)
	      {
	          mpu_fault_timing = 0;
	          mpu_fault_start_tick = 0;
	      }
	          int16_t gx = (int16_t)((uint16_t)mpu_raw_data[8] << 8 |
	                                 mpu_raw_data[9]);

	          int16_t gy = (int16_t)((uint16_t)mpu_raw_data[10] << 8 |
	                                 mpu_raw_data[11]);

	          int16_t gz = (int16_t)((uint16_t)mpu_raw_data[12] << 8 |
	                                 mpu_raw_data[13]);

	          gyro_x_sum += gx;
	          gyro_y_sum += gy;
	          gyro_z_sum += gz;

	          gyro_calibration_count++;

	          // 累计完成200组采样
	          if (gyro_calibration_count >= 200)
	          {
	              gyro_x_bias = gyro_x_sum / 200;
	              gyro_y_bias = gyro_y_sum / 200;
	              gyro_z_bias = gyro_z_sum / 200;

	              gyro_calibration_ok = 1;
	              gyro_calibration_count = 0;
	          }
	      }
	      else
	      {
	          // 采样失败，清空本轮校准数据
	          gyro_calibration_count = 0;
	          gyro_x_sum = 0;
	          gyro_y_sum = 0;
	          gyro_z_sum = 0;

	          mpu_data_ready = 0;
	          mpu_recovery_count = 0;
	          mpu_communication_recovered = 0;

	          // 记录故障开始时间
	          if (mpu_fault_timing == 0)
	          {
	              mpu_fault_start_tick = HAL_GetTick();
	              mpu_fault_timing = 1;
	          }
	      }
	  }

	  // 舵机临时测试代码已移除，等待统一运动控制模块驱动

	  if (gyro_calibration_ok == 1 &&
	      HAL_I2C_Mem_Read(&hi2c1,
	                       mpu_found_addr << 1,
	                       0x3B,
	                       I2C_MEMADD_SIZE_8BIT,
	                       (uint8_t *)mpu_raw_data,
	                       14,
						   10) == HAL_OK)
	  {
	      mpu_data_ready = 1;
	      // I2C通信成功：处理故障计时与恢复计数
	      if (mpu_fault == 0)
	      {
	          // 尚未锁存故障，成功读取后清除故障计时
	          mpu_fault_timing = 0;
	          mpu_fault_start_tick = 0;
	          mpu_recovery_count = 0;
	      }
	      else
	      {
	    	  // 已进入故障状态：保持禁止运动
	    	     mpu_motion_permit = 0;
	    	     // 已进入故障状态：保持禁止运动
	    	     mpu_motion_permit = 0;

	    	     // 连续读取成功，达到10次后请求重新初始化
	    	     if (mpu_recovery_count < 10)
	    	     {
	    	         mpu_recovery_count++;
	    	     }

	    	     if (mpu_recovery_count >= 10)
	    	     {
	    	         if (mpu_recovery_state == 0)
	    	         {
	    	             mpu_recovery_state = 1;
	    	         }
	    	         else if (mpu_recovery_state == 3 &&
	    	                  gyro_calibration_ok == 1)
	    	         {
	    	             // 重新初始化、零偏校准及连续读取均已完成
	    	             mpu_communication_recovered = 1;
	    	             mpu_recovery_state = 4;
	    	         }
	    	     }
	      }
	      // 解析加速度数据
	      accel_x = (int16_t)((uint16_t)mpu_raw_data[0] << 8 | mpu_raw_data[1]);
	      accel_y = (int16_t)((uint16_t)mpu_raw_data[2] << 8 | mpu_raw_data[3]);
	      accel_z = (int16_t)((uint16_t)mpu_raw_data[4] << 8 | mpu_raw_data[5]);

	      // MPU6050 加速度计水平零点修正
	      float ax = (float)accel_x - 850.0f;
	      float ay = (float)accel_y - 225.0f;
	      float az = (float)accel_z;

	      // 根据加速度计算静态倾角
	      pitch_angle = atan2f(-ax, sqrtf(ay * ay + az * az))
	                    * 180.0f / 3.1415926f;

	      roll_angle = atan2f(ay, az)
	                   * 180.0f / 3.1415926f;
	      // 解析陀螺仪数据
	      // 解析陀螺仪原始数据并扣除零偏
	      int16_t gyro_x_raw = (int16_t)((uint16_t)mpu_raw_data[8] << 8 |
	                                     mpu_raw_data[9]);

	      int16_t gyro_y_raw = (int16_t)((uint16_t)mpu_raw_data[10] << 8 |
	                                     mpu_raw_data[11]);

	      int16_t gyro_z_raw = (int16_t)((uint16_t)mpu_raw_data[12] << 8 |
	                                     mpu_raw_data[13]);

	      if (gyro_calibration_ok == 1)
	      {
	          gyro_x = gyro_x_raw - gyro_x_bias;
	          gyro_y = gyro_y_raw - gyro_y_bias;
	          gyro_z = gyro_z_raw - gyro_z_bias;
	      }
	      else
	      {
	          gyro_x = 0;
	          gyro_y = 0;
	          gyro_z = 0;
	      }
	  }
	  else
	  {
		  mpu_data_ready = 0;
		  // 读取失败：清零连续成功计数
		  mpu_recovery_count = 0;


		  // 通信中断，恢复标志清零
		  mpu_communication_recovered = 0;
		    // 恢复验证阶段再次断线：重新启动恢复流程
		    if (gyro_calibration_ok == 1 &&
		        (mpu_recovery_state == 3 ||
		         mpu_recovery_state == 4))
		    {
		        mpu_recovery_state = 0;
		    }

		     // 只有完成陀螺仪校准后，才开始监测正常读取故障
		     if (gyro_calibration_ok == 1)
		     {
		         // 第一次读取失败：记录故障开始时间
		         if (mpu_fault_timing == 0)
		         {
		             mpu_fault_start_tick = HAL_GetTick();
		             mpu_fault_timing = 1;
		         }
		     }
	  }
	  // I2C故障持续超过1秒：进入安全状态
	  if (mpu_fault_timing == 1 &&
	      mpu_fault == 0 &&
	      (HAL_GetTick() - mpu_fault_start_tick) >= 1000U)
	  {
		  // 锁存故障并进入安全状态
		  mpu_fault = 1;
		  Robot_Report_Fault();

		  mpu_safe_state = 1;
		  mpu_data_ready = 0;
		  mpu_motion_permit = 0;

	      // 停止TIM2全部四路PWM输出
	      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
	      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
	      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
	      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);
	  }

  }
  /* USER CODE END 3 */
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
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
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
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
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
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
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        motion_update_flag = 1;
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
