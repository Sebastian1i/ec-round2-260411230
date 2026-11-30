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
#include <math.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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

/* USER CODE BEGIN PV */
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
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* USER CODE BEGIN 2 */


  /*HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);*/
  // MPU6050 WHO_AM_I 身份识别测试
    uint8_t mpu_addr_list[2] = {0x68, 0x69};
    uint8_t reg_addr = 0x75;
    uint8_t data = 0;

    for (uint8_t i = 0; i < 2; i++)
    {
        uint8_t addr = mpu_addr_list[i] << 1;

        if (HAL_I2C_IsDeviceReady(&hi2c1, addr, 3, 100) == HAL_OK)
        {
            mpu_found_addr = mpu_addr_list[i];

            if (HAL_I2C_Mem_Read(&hi2c1,
                                 addr,
                                 reg_addr,
                                 I2C_MEMADD_SIZE_8BIT,
                                 &data,
                                 1,
                                 100) == HAL_OK)
            {
                mpu_who_am_i = data;
                mpu_read_ok = 1;
            }

            break;
        }
    }
  // MPU6050 初始化
  if (mpu_read_ok == 1)
  {
      uint8_t reg_value;

      // 退出睡眠模式
      reg_value = 0x00;
      if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                            0x6B, I2C_MEMADD_SIZE_8BIT,
                            &reg_value, 1, 100) == HAL_OK)
      {
          HAL_Delay(100);

          // 数字低通滤波器
          reg_value = 0x03;
          if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                                0x1A, I2C_MEMADD_SIZE_8BIT,
                                &reg_value, 1, 100) == HAL_OK)
          {
              // 采样率 100Hz
              reg_value = 0x09;
              if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                                    0x19, I2C_MEMADD_SIZE_8BIT,
                                    &reg_value, 1, 100) == HAL_OK)
              {
                  // 陀螺仪 ±250°/s
                  reg_value = 0x00;
                  if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                                        0x1B, I2C_MEMADD_SIZE_8BIT,
                                        &reg_value, 1, 100) == HAL_OK)
                  {
                      // 加速度计 ±2g
                      reg_value = 0x00;
                      if (HAL_I2C_Mem_Write(&hi2c1, mpu_found_addr << 1,
                                            0x1C, I2C_MEMADD_SIZE_8BIT,
                                            &reg_value, 1, 100) == HAL_OK)
                      {
                          mpu_init_ok = 1;
                      }
                  }
              }
          }
      }
  }
  // MPU6050 启动初始化失败：立即进入安全状态
  if (mpu_init_ok == 0)
  {
      mpu_fault = 1;
      mpu_safe_state = 1;
      mpu_data_ready = 0;
      mpu_motion_permit = 0;

      // 确保四路PWM均停止
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  // MPU6050 陀螺仪上电自动零偏校准
	  if (gyro_calibration_ok == 0 && mpu_init_ok == 1)
	  {
	      gyro_x_sum = 0;
	      gyro_y_sum = 0;
	      gyro_z_sum = 0;

	      uint8_t calibration_failed = 0;

	      // 连续采集200组数据
	      for (uint16_t i = 0; i < 200; i++)
	      {
	          if (HAL_I2C_Mem_Read(&hi2c1,
	                               mpu_found_addr << 1,
	                               0x3B,
	                               I2C_MEMADD_SIZE_8BIT,
	                               (uint8_t *)mpu_raw_data,
	                               14,
	                               10) == HAL_OK)
	          {
	        	  if (mpu_fault == 0 && mpu_safe_state == 0)
	        	  {
	        	      // 校准阶段通信恢复，清除尚未锁存的故障计时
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
	          }
	          else
	          {
	              calibration_failed = 1;
	              break;
	          }

	          HAL_Delay(10);
	      }

	      if (calibration_failed == 0)
	      {
	          gyro_x_bias = gyro_x_sum / 200;
	          gyro_y_bias = gyro_y_sum / 200;
	          gyro_z_bias = gyro_z_sum / 200;

	          gyro_calibration_ok = 1;
	      }
	      else
	      {
	    	  gyro_calibration_ok = 0;
	    	      mpu_data_ready = 0;

	    	      // 校准阶段I2C读取失败：记录故障开始时间
	    	      if (mpu_fault_timing == 0)
	    	      {
	    	          mpu_fault_start_tick = HAL_GetTick();
	    	          mpu_fault_timing = 1;
	    	      }
	      }
	  }

	  // 三只舵机先回到中位
	  /*__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1500);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1500);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1500);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 750);
	  HAL_Delay(2000);

	  // 测试 A1：PA0 / TIM2_CH1
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1400);
	  HAL_Delay(1000);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1600);
	  HAL_Delay(1000);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1500);
	  HAL_Delay(1500);

	  // 测试 A2：PA1 / TIM2_CH2
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1400);
	  HAL_Delay(1000);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1600);
	  HAL_Delay(1000);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 1500);
	  HAL_Delay(1500);

	  // 测试 A3：PA2 / TIM2_CH3
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1400);
	  HAL_Delay(1000);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1600);
	  HAL_Delay(1000);
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 1500);
	  HAL_Delay(2000);


	  //夹爪，pa3，ch4
	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 750);
	  HAL_Delay(2000);

	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 700);
	  HAL_Delay(2000);

	  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 710);
	  HAL_Delay(2000);*/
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
	      if (mpu_fault == 0 && mpu_safe_state == 0)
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
	          // 已进入故障状态：记录连续成功次数，但不自动解除安全锁
	          if (mpu_recovery_count < 10)
	          {
	              mpu_recovery_count++;
	          }
	          // 连续成功读取达到10次，标记通信恢复
	          if (mpu_recovery_count >= 10)
	          {
	              mpu_communication_recovered = 1;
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
		  // 读取失败：连续成功计数清零
		  mpu_recovery_count = 0;
		  // 通信中断，恢复标志清零
		  mpu_communication_recovered = 0;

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
	      mpu_safe_state = 1;
	      mpu_data_ready = 0;
	      mpu_motion_permit = 0;

	      // 停止TIM2全部四路PWM输出
	      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
	      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
	      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_3);
	      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_4);
	  }
	  HAL_Delay(10);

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
