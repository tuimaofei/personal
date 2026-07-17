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
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "YIS106.h"
#include "imu_attitude.h"
#include "vofa.h"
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

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void DWT_Init(void);
static uint32_t DWT_GetMicros(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
YIS106_HandleTypeDef yis106_handle;
YIS106_Data_t yis_data;
IMU_Attitude_t imu_attitude;
static uint8_t yis106_ready = 0U;
static uint8_t vofa_ready = 0U;
static YIS106_StatusTypeDef yis106_last_status = YIS106_ERROR_TIMEOUT;
static uint32_t yis106_next_retry_ms = 0U;
static uint32_t vofa_next_retry_ms = 0U;
#define APP_INIT_RETRY_MS 1000U

static void DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t DWT_GetMicros(void)
{
  uint32_t cycles_per_us = SystemCoreClock / 1000000U;

  if (cycles_per_us == 0U || (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
    return HAL_GetTick() * 1000U;
  }

  return DWT->CYCCNT / cycles_per_us;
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
  DWT_Init();

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  IMU_Attitude_Init(&imu_attitude, 0);
  yis106_last_status = YIS106_Begin(&yis106_handle, &huart2);
  yis106_ready = (yis106_last_status == YIS106_OK) ? 1U : 0U;
  yis106_next_retry_ms = HAL_GetTick() + APP_INIT_RETRY_MS;
  vofa_ready = VOFA_Init(&huart3, 921600U) ? 1U : 0U;
  vofa_next_retry_ms = HAL_GetTick() + APP_INIT_RETRY_MS;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
        static uint32_t vofa_start_timestamp_us = 0U;
        static uint8_t vofa_time_started = 0U;

        if (!yis106_ready && (int32_t)(HAL_GetTick() - yis106_next_retry_ms) >= 0) {
            yis106_last_status = YIS106_Begin(&yis106_handle, &huart2);
            yis106_ready = (yis106_last_status == YIS106_OK) ? 1U : 0U;
            yis106_next_retry_ms = HAL_GetTick() + APP_INIT_RETRY_MS;
        }
        if (!vofa_ready && (int32_t)(HAL_GetTick() - vofa_next_retry_ms) >= 0) {
            vofa_ready = VOFA_Init(&huart3, 921600U) ? 1U : 0U;
            vofa_next_retry_ms = HAL_GetTick() + APP_INIT_RETRY_MS;
        }
        if (yis106_ready) {
            YIS106_Task(&yis106_handle);
        }

        while (yis106_ready && YIS106_GetData(&yis106_handle, &yis_data)) {
            if (yis_data.accel_valid && yis_data.angle_valid &&
                yis_data.quaternion_valid && yis_data.euler_valid) {
                uint32_t timestamp_us;
#if (YIS106_USE_MAG != 0)
                bool mag_valid = yis_data.mag_cal_valid || yis_data.mag_norm_valid || yis_data.mag_valid;
                float mag_x = yis_data.mag_cal_valid ? yis_data.mag_cal_x :
                              (yis_data.mag_norm_valid ? yis_data.mag_norm_x : yis_data.mag_x);
                float mag_y = yis_data.mag_cal_valid ? yis_data.mag_cal_y :
                              (yis_data.mag_norm_valid ? yis_data.mag_norm_y : yis_data.mag_y);
                float mag_z = yis_data.mag_cal_valid ? yis_data.mag_cal_z :
                              (yis_data.mag_norm_valid ? yis_data.mag_norm_z : yis_data.mag_z);
#endif

                if (yis_data.sample_timestamp_valid) {
                    timestamp_us = yis_data.sample_timestamp;
                } else if (yis_data.data_ready_timestamp_valid) {
                    timestamp_us = yis_data.data_ready_timestamp;
                } else {
                    timestamp_us = DWT_GetMicros();
                }

#if (YIS106_USE_MAG != 0)
                (void)IMU_Attitude_Update9Axis(&imu_attitude,
                                               yis_data.accel_x,
                                               yis_data.accel_y,
                                               yis_data.accel_z,
                                               yis_data.angle_x,
                                               yis_data.angle_y,
                                               yis_data.angle_z,
                                               mag_x,
                                               mag_y,
                                               mag_z,
                                               mag_valid,
                                               timestamp_us);
#else
                (void)IMU_Attitude_Update(&imu_attitude,
                                           yis_data.accel_x,
                                           yis_data.accel_y,
                                           yis_data.accel_z,
                                           yis_data.angle_x,
                                           yis_data.angle_y,
                                           yis_data.angle_z,
                                           timestamp_us);
#endif

                if (yis_data.euler_valid && !imu_attitude.euler_aligned) {
                    IMU_Attitude_AlignPitch(&imu_attitude, yis_data.pitch);
                }

                if (imu_attitude.initialized && vofa_ready) {
                    float time_s;

                    if (vofa_time_started == 0U) {
                        vofa_start_timestamp_us = timestamp_us;
                        vofa_time_started = 1U;
                    }

                    time_s = (float)(timestamp_us - vofa_start_timestamp_us) * 0.000001f;
                    VOFA_Data(17U,
                              time_s,
                              yis_data.accel_x,
                              yis_data.accel_y,
                              yis_data.accel_z,
                              yis_data.angle_x,
                              yis_data.angle_y,
                              yis_data.angle_z,
                              yis_data.q0,
                              yis_data.q1,
                              yis_data.q2,
                              yis_data.q3,
                              imu_attitude.output_q0,
                              imu_attitude.output_q1,
                              imu_attitude.output_q2,
                              imu_attitude.output_q3,
                              yis_data.yaw,
                              imu_attitude.yaw);
                }
            }
        }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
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
