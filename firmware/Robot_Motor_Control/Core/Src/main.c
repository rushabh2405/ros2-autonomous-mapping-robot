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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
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
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
int8_t left_last_dir = 0;
int8_t right_last_dir = 0;

uint16_t prev_left_raw = 0;
uint16_t prev_right_raw = 0;

volatile float left_rpm = 0.0f;
volatile float right_rpm = 0.0f;

uint32_t last_time = 0;

#define COUNTS_PER_REV 490.0f
#define PWM_MAX        999
#define PWM_MIN        0.0f
#define MAX_CMD_RPM    200.0f

/* Temporary targets
   Later these will come from Raspberry Pi / ROS2 */
float left_target_rpm  = 0.0f;
float right_target_rpm = 0.0f;

/* PID gains - starting values */
float Kp = 2.0f;
float Ki = 1.5f;

float left_integral = 0.0f;
float right_integral = 0.0f;

float left_pwm = 0.0f;
float right_pwm = 0.0f;

/* UART command reception */
char rx_buffer[32];
char command_buffer[32];

uint8_t rx_index = 0;
uint8_t rx_byte;

volatile uint8_t command_ready = 0;

uint32_t last_command_time = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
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

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

  /* Motor 1 direction *//* Motor 2 direction */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);   // Motor 1
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET); // Motor 2

  /* 0% PWM duty cycle */
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

  /* Initialize encoder references */
  prev_left_raw =(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

  prev_right_raw =(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

  last_time = HAL_GetTick();

  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if (command_ready)
	  {
	      float left_cmd = 0.0f;
	      float right_cmd = 0.0f;

	      if (sscanf(command_buffer, "%f,%f",
	                 &left_cmd, &right_cmd) == 2)
	      {
	          /* Limit target RPM to +/-200 */
	          if (left_cmd > MAX_CMD_RPM)
	              left_cmd = MAX_CMD_RPM;

	          if (left_cmd < -MAX_CMD_RPM)
	              left_cmd = -MAX_CMD_RPM;

	          if (right_cmd > MAX_CMD_RPM)
	              right_cmd = MAX_CMD_RPM;

	          if (right_cmd < -MAX_CMD_RPM)
	              right_cmd = -MAX_CMD_RPM;

	          left_target_rpm = left_cmd;
	          right_target_rpm = right_cmd;

	          last_command_time = HAL_GetTick();

//	          printf("New target: L=%.1f R=%.1f\r\n",
//	                 left_target_rpm,
//	                 right_target_rpm);
	      }

	      command_ready = 0;
	  }

	  /* Communication safety timeout */
	  if ((HAL_GetTick() - last_command_time > 500) &&
	          (left_target_rpm != 0.0f || right_target_rpm != 0.0f))
	      {
	          left_target_rpm = 0.0f;
	          right_target_rpm = 0.0f;

	          left_integral = 0.0f;
	          right_integral = 0.0f;

	          left_pwm = 0.0f;
	          right_pwm = 0.0f;

	          __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
	          __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

	          printf("COMM TIMEOUT - MOTORS STOPPED\r\n");
	      }

	  uint32_t now = HAL_GetTick();
	  if (now - last_time >= 100)
	  {
	      float dt = (now - last_time) / 1000.0f; // Exact elapsed time (~0.100s)
	      last_time = now;                        // Reset timer BEFORE printf

	      uint16_t left_raw = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
	      uint16_t right_raw =(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

	      int16_t delta_left = (int16_t)(left_raw - prev_left_raw);
	      int16_t delta_right = -(int16_t)(right_raw - prev_right_raw);

	      prev_left_raw = left_raw;
	      prev_right_raw = right_raw;

	      /* Calculate exact RPM using real dt */
	      left_rpm = (delta_left * 60.0f) / (COUNTS_PER_REV * dt);
	      right_rpm = (delta_right * 60.0f) / (COUNTS_PER_REV * dt);

	      /* PI Controller */
	      /* Use target magnitude for speed control */
	      float left_target_abs = (left_target_rpm >= 0.0f) ? left_target_rpm : -left_target_rpm;
	      float right_target_abs = (right_target_rpm >= 0.0f) ? right_target_rpm : -right_target_rpm;

	      int8_t left_dir = 0;
	      int8_t right_dir = 0;

	      if (left_target_rpm > 0.0f)	left_dir = 1;
	      else if (left_target_rpm < 0.0f)	left_dir = -1;

	      if (right_target_rpm > 0.0f)	right_dir = 1;
	      else if (right_target_rpm < 0.0f)	right_dir = -1;

	      if (left_dir != 0 && left_last_dir != 0 && left_dir != left_last_dir)	{
	          left_integral = 0.0f;
	      }

	      if (right_dir != 0 &&	right_last_dir != 0 &&	right_dir != right_last_dir)	{
	          right_integral = 0.0f;
	      }

	      left_last_dir = left_dir;
	      right_last_dir = right_dir;

	      /* Feedforward PWM based on requested RPM */
	      float left_base_pwm = (left_target_abs / 200.0f) * 685.0f;
	      float right_base_pwm =(right_target_abs / 200.0f) * 685.0f;

	      /* Use measured RPM magnitude */
	      float left_rpm_aligned = left_rpm * left_dir;
	      float right_rpm_aligned = right_rpm * right_dir;

	      char tx_buffer[64];
	      snprintf(tx_buffer,sizeof(tx_buffer),"RPM,%.1f,%.1f\r\n",
	          left_rpm,right_rpm);
	      HAL_UART_Transmit(&huart2,(uint8_t *)tx_buffer,strlen(tx_buffer),100);

	      float left_error =left_target_abs - left_rpm_aligned;
	      float right_error =right_target_abs - right_rpm_aligned;

	      /* LEFT MOTOR DIRECTION */
	      if (left_target_rpm > 0.0f)
	      {
	          /* Forward */
	          HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
	      }
	      else if (left_target_rpm < 0.0f)
	      {
	          /* Reverse */
	          HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
	      }


	      /* RIGHT MOTOR DIRECTION */
	      if (right_target_rpm > 0.0f)
	      {
	          /* Forward */
	          HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
	      }
	      else if (right_target_rpm < 0.0f)
	      {
	          /* Reverse */
	          HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
	      }

	      float left_pwm_test =left_base_pwm + (Kp * left_error)+ (Ki * left_integral);
	      float right_pwm_test =right_base_pwm+ (Kp * right_error)+ (Ki * right_integral);

	      /* Conditional anti-windup + integral activation zone */

	      if (left_error < 60.0f && left_error > -60.0f)
	      {
	          if (!((left_pwm_test >= PWM_MAX && left_error > 0.0f) ||
	                (left_pwm_test <= PWM_MIN && left_error < 0.0f)))
	          {
	              left_integral += left_error * dt;
	          }
	      }

	      if (right_error < 60.0f && right_error > -60.0f)
	      {
	          if (!((right_pwm_test >= PWM_MAX && right_error > 0.0f) ||
	                (right_pwm_test <= PWM_MIN && right_error < 0.0f)))
	          {
	              right_integral += right_error * dt;
	          }
	      }

	      /* Anti-windup clamp */
	      if (left_integral > 200.0f) left_integral = 200.0f;
	      if (left_integral < -200.0f) left_integral = -200.0f;
	      if (right_integral > 200.0f) right_integral = 200.0f;
	      if (right_integral < -200.0f) right_integral = -200.0f;

	      // Base PWM gives the expected power,
	      // +Kp corrects the current speed error,and
	      // +Ki corrects error that continues over time.
	      /* Apply Ki only when speed error is within +/-30 RPM of the target */
	      if (left_target_rpm == 0.0f) {
	          left_pwm = 0.0f;
	          left_integral = 0.0f;
	      } else {
	    	  left_pwm = left_base_pwm + (Kp * left_error)+ (Ki * left_integral);
	      }

	      if (right_target_rpm == 0.0f)	{
	          right_pwm = 0.0f;
	          right_integral = 0.0f;
	      }
	      else	{
	    	  right_pwm = right_base_pwm+ (Kp * right_error)+ (Ki * right_integral);
	      }

	      /* Clamp PWM */
	      if (left_pwm > PWM_MAX) left_pwm = PWM_MAX;
	      if (left_pwm < PWM_MIN) left_pwm = PWM_MIN;
	      if (right_pwm > PWM_MAX) right_pwm = PWM_MAX;
	      if (right_pwm < PWM_MIN) right_pwm = PWM_MIN;

	      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)left_pwm);
	      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)right_pwm);


//	      printf("L: %.1f RPM (PWM %.0f) | R: %.1f RPM (PWM %.0f)\r\n",
//	             left_rpm, left_pwm, right_rpm, right_pwm);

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 15;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI1;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB4 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        if ((rx_byte == '\n' || rx_byte == '\r') && rx_index > 0)
        {
            rx_buffer[rx_index] = '\0';

            if (!command_ready)
            {
                for (uint8_t i = 0; i <= rx_index; i++)
                {
                    command_buffer[i] = rx_buffer[i];
                }

                command_ready = 1;
            }

            rx_index = 0;
        }
        else if (rx_byte != '\n' && rx_byte != '\r')
        {
            if (rx_index < sizeof(rx_buffer) - 1)
            {
                rx_buffer[rx_index++] = rx_byte;
            }
            else
            {
                rx_index = 0;
            }
        }

        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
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
  __disable_irq();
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
