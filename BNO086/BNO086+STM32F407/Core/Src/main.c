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
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bno086.h"
#include "vofa.h"

#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  float q0;
  float q1;
  float q2;
  float q3;
  float yaw;
  float pitch;
  float roll;
} imu_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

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

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define BNO086_Q14_TO_FLOAT(raw)         ((float)(raw) / 16384.0f)
#define BNO086_RAD_TO_DEG                (57.2957795f)
#define BNO086_QUAT_NORM_MIN             (0.75f)
#define BNO086_QUAT_NORM_MAX             (1.25f)

bno086_rotation_vector_t rotation;
uint8_t bno_ready;
bno086_status_t bno_status;
uint16_t bno_read_timeout_count;
imu_t imu;

static float clamp_float(float value, float min_value, float max_value)
{
  if(value < min_value)
  {
    return min_value;
  }

  if(value > max_value)
  {
    return max_value;
  }

  return value;
}

static uint8_t vofa_send_euler(const bno086_rotation_vector_t *rotation_data)
{
  float qw = BNO086_Q14_TO_FLOAT(rotation_data->q0);
  float qx = BNO086_Q14_TO_FLOAT(rotation_data->q1);
  float qy = BNO086_Q14_TO_FLOAT(rotation_data->q2);
  float qz = BNO086_Q14_TO_FLOAT(rotation_data->q3);
  float norm = sqrtf((qw * qw) + (qx * qx) + (qy * qy) + (qz * qz));
  float yaw;
  float pitch;
  float roll;

  if(norm < BNO086_QUAT_NORM_MIN || norm > BNO086_QUAT_NORM_MAX)
  {
    return 0;
  }

  qw /= norm;
  qx /= norm;
  qy /= norm;
  qz /= norm;

  imu.q0 = qw;
  imu.q1 = qx;
  imu.q2 = qy;
  imu.q3 = qz;

  roll = atan2f((2.0f * ((qw * qx) + (qy * qz))),
                (1.0f - (2.0f * ((qx * qx) + (qy * qy))))) * BNO086_RAD_TO_DEG;
  pitch = asinf(clamp_float(2.0f * ((qw * qy) - (qz * qx)), -1.0f, 1.0f)) * BNO086_RAD_TO_DEG;
  yaw = atan2f((2.0f * ((qw * qz) + (qx * qy))),
               (1.0f - (2.0f * ((qy * qy) + (qz * qz))))) * BNO086_RAD_TO_DEG;

  imu.yaw = yaw;
  imu.pitch = pitch;
  imu.roll = roll;

  vofa_data(3U, yaw, pitch, roll);
  return 1;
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
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  bno_status = bno086_init();
  bno_ready = (bno_status == BNO086_STATUS_OK);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if(!bno_ready)
    {
      HAL_Delay(1000U);
      bno_status = bno086_init();
      bno_ready = (bno_status == BNO086_STATUS_OK);
      bno_read_timeout_count = 0U;
    }
    else
    {
      bno_status = bno086_read_rotation_vector(&rotation);
      if(bno_status == BNO086_STATUS_OK)
      {
        bno_read_timeout_count = 0U;
        (void)vofa_send_euler(&rotation);
      }
      else if(bno_status == BNO086_STATUS_READ_INT_TIMEOUT)
      {
        bno_read_timeout_count++;
        if(bno_read_timeout_count >= 100U)
        {
          bno_ready = 0U;
          bno_read_timeout_count = 0U;
        }
      }
      else
      {
        bno_ready = 0U;
        bno_read_timeout_count = 0U;
      }
    }

    HAL_Delay(1U);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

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
