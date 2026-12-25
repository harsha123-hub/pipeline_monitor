/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (Pipeline Safety Monitor - ADC + DO)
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
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* HC-SR04 Ultrasonic Sensor pins */
#define TRIG_PORT          GPIOA
#define TRIG_PIN           GPIO_PIN_8   /* Nucleo D7 */
#define ECHO_PORT          GPIOA
#define ECHO_PIN           GPIO_PIN_9   /* Nucleo D8 (5V-tolerant) */

/* MQ-2 Gas/Smoke Sensor digital pin (kept alongside analog PA0 / ADC1_IN0) */
#define MQ2_DO_PORT        GPIOA
#define MQ2_DO_PIN         GPIO_PIN_10  /* Nucleo D2 (5V-tolerant) */

/* Most MQ-2 LM393 modules output LOW when smoke/gas is detected.
 * Change to GPIO_PIN_SET if DO reads 1 nonstop in clean air. */
#define MQ2_ACTIVE_STATE   GPIO_PIN_RESET

/* Optional onboard green LED (LD2 on Nucleo-F103RB) */
#define LD2_PORT           GPIOA
#define LD2_PIN            GPIO_PIN_5

/* Local LED warning thresholds & ultrasonic timeout */
#define GAS_CRIT_ADC       2200U
#define PROX_CRIT_CM       20.0f
#define ECHO_TIMEOUT_US    30000U       /* 30 ms timeout (~5 m max wait) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void delay_us(uint16_t us);
static uint32_t read_mq2_adc(void);
static float read_hcsr04_cm(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void delay_us(uint16_t us)
{
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  while (__HAL_TIM_GET_COUNTER(&htim2) < us)
  {
  }
}

static uint32_t read_mq2_adc(void)
{
  uint32_t sum = 0;
  uint32_t valid = 0;
  const uint32_t samples = 8;

  for (uint32_t i = 0; i < samples; i++)
  {
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 20) == HAL_OK)
    {
      sum += HAL_ADC_GetValue(&hadc1);
      valid++;
    }
    HAL_ADC_Stop(&hadc1);
  }
  return (valid > 0U) ? (sum / valid) : 0U;
}

static float read_hcsr04_cm(void)
{
  /* Send 10 us trigger pulse to HC-SR04 TRIG (PA8) */
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
  delay_us(2);
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);
  delay_us(10);
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);

  /* Wait for ECHO (PA9) to go HIGH */
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_RESET)
  {
    if (__HAL_TIM_GET_COUNTER(&htim2) > ECHO_TIMEOUT_US)
    {
      return 0.0f;
    }
  }

  /* Measure how long ECHO (PA9) stays HIGH (1 tick = 1 us at PSC = 63) */
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_SET)
  {
    if (__HAL_TIM_GET_COUNTER(&htim2) > ECHO_TIMEOUT_US)
    {
      return 0.0f;
    }
  }

  uint32_t echo_us = __HAL_TIM_GET_COUNTER(&htim2);
  float dist_cm = ((float)echo_us * 0.0343f) / 2.0f;

  /* Ignore invalid out-of-range readings (HC-SR04 max ~400 cm) */
  if (dist_cm < 0.0f || dist_cm > 400.0f)
  {
    return 0.0f;
  }
  return dist_cm;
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
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  /* Start TIM2 (1 MHz / 1 us tick counter) and calibrate ADC1 */
  HAL_TIM_Base_Start(&htim2);
  HAL_ADCEx_Calibration_Start(&hadc1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t gas_adc = read_mq2_adc();
    uint32_t gas_do  = (HAL_GPIO_ReadPin(MQ2_DO_PORT, MQ2_DO_PIN) == MQ2_ACTIVE_STATE) ? 1U : 0U;
    float distance_cm = read_hcsr04_cm();

    /* Light onboard LD2 LED (PA5) on critical gas ADC or critical proximity */
    GPIO_PinState alarm_led = (gas_adc >= GAS_CRIT_ADC || (distance_cm > 0.0f && distance_cm <= PROX_CRIT_CM))
                              ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(LD2_PORT, LD2_PIN, alarm_led);

    /* Format distance using integer math (avoids needing -u _printf_float) */
    int dist_x10 = (int)(distance_cm * 10.0f + 0.5f);
    int dist_whole = dist_x10 / 10;
    int dist_dec = dist_x10 % 10;

    char tx_buf[80];
    int len = snprintf(tx_buf, sizeof(tx_buf), "GAS:%lu,DIST:%d.%d,DO:%lu\r\n",
                       (unsigned long)gas_adc, dist_whole, dist_dec, (unsigned long)gas_do);
    if (len > 0 && len < (int)sizeof(tx_buf))
    {
      HAL_UART_Transmit(&huart2, (uint8_t *)tx_buf, (uint16_t)len, 100);
    }

    HAL_Delay(250); /* ~4 updates/sec; leaves plenty of echo settle time */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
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
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
