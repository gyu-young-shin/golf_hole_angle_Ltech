/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include "stdio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mpu6050.h"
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
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

#ifdef __GNUC__
/* GNU GCC 컴파일러용 printf 리디렉션 */
int __io_putchar(int ch)
#else
int fputc(int ch, FILE *f)
#endif
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void Sound_Command(uint8_t n);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// mpu6050_t mpu;
mpu6050_t mpu = {0};
volatile uint32_t tim1_ms = 0;   // TIM1이 1ms마다 증가시킬 카운터
volatile uint32_t tim1s_ms = 0;  // TIM1이 1ms마다 증가시킬 카운터
volatile uint32_t tim100_ms = 0; // TIM1이 100ms마다 증가시킬 카운터

uint8_t btn_press_start = 0;      // 눌린 시각(ms)
uint8_t btn_long_active = 0;      // 길게 누름 이미 처리했는지 여부
const uint32_t LONG_PRESS_MS = 3; // 3초 이상 누름 기준

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

  /* USER CODE BEGIN 1 */
  static uint8_t btn_prev = 0;     // 직전 안정 상태 (1: not pressed, 0: pressed)
  static uint8_t btn_vol_prev = 0; // 직전 안정 상태 (1: not pressed, 0: pressed)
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
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();

  MX_TIM1_Init();                // <-- 반드시 초기화
  HAL_TIM_Base_Start_IT(&htim1); // <-- 인터럽트 시작

  /* USER CODE BEGIN 2 */
  // --- 초기 상태 설정 ---
  HAL_GPIO_WritePin(SCKK_GPIO_Port, SCKK_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(SDATA_GPIO_Port, SDATA_Pin, GPIO_PIN_RESET);

  HAL_Delay(10);
  printf("=== STM32 UART printf test ===\r\n");

  //Sound_Command(0x01);

  HAL_Delay(100);

  //Sound_Command(0x02);

  //-------------------------------------------------------------------------
  // ... init들 (I2C/UART/TIM1 1ms tick) ...

  // 기본 init (WHO_AM_I 체크 및 전원/기본 설정)
  if (!mpu6050_init(&mpu, &hi2c1, MPU6050_ADDR_AD0_LOW,
                    MPU6050_GYRO_FS_500DPS, // 어차피 begin_angleY에서 재설정
                    MPU6050_ACCEL_FS_2G,
                    MPU6050_DLPF_44HZ,
                    1000))
  {
    printf("MPU init fail: WHO=0x%02X\r\n", mpu6050_whoami(&mpu));
    Error_Handler();
  }
  // Arduino 코드 동등: calmThDps=예: 0.8 dps, 샘플 1200회
  // if (!mpu6050_begin_angleY(&mpu, 0.8f, 1200))
  if (!mpu6050_begin_angleY(&mpu, /*calmThDps=*/0.8f, /*calib_samples=*/600))
  {
    printf("AngleY begin fail\r\n");
    Error_Handler();
  }
  mpu6050_setCalmThreshold(&mpu, 1.2f); // 현장 노이즈 많으면 올림

  //-------------------------------------------------------------------------
  // HAL_Delay(100);
  // printf("\r\n[BOOT] MPU6050 + Kalman(R/P)\r\n");

  // mpu6050_t mpu = {0};
  // if (!mpu6050_init(&mpu, &hi2c1, MPU6050_ADDR_AD0_LOW,
  //                   MPU6050_GYRO_FS_500DPS, MPU6050_ACCEL_FS_2G,
  //                   MPU6050_DLPF_44HZ, 200))
  // {
  //   if (!mpu6050_init(&mpu, &hi2c1, MPU6050_ADDR_AD0_HIGH,
  //                     MPU6050_GYRO_FS_500DPS, MPU6050_ACCEL_FS_2G,
  //                     MPU6050_DLPF_44HZ, 200))
  //   {
  //     printf("MPU init FAIL, WHO=0x%02X\r\n", mpu6050_whoami(&mpu));
  //     Error_Handler();
  //   }
  // }
  // printf("WHO=0x%02X\r\n", mpu6050_whoami(&mpu));

  // mpu6050_kf_t kf_roll, kf_pitch;
  // if (!mpu6050_begin_rpy_kalman(&mpu, &kf_roll, &kf_pitch, /*calib_samples=*/1000))
  // {
  //   printf("begin kalman FAIL\r\n");
  //   Error_Handler();
  // }

  // mpu6050_att_t att = {0};

  //-------------------------------------------------------------------------

  HAL_Delay(500);

  HAL_GPIO_WritePin(POWER_OUT_GPIO_Port, POWER_OUT_Pin, GPIO_PIN_SET);   // POWER_OUT = 1
  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_SET); // STATUS_LED = 1

  tim1_ms = 0;
  uint32_t next_tick = tim1_ms + 100;  // 첫 실행 시각 = 지금 +10ms
  uint32_t next_tick1 = tim1_ms + 200; // 첫 실행 시각 = 지금 +10ms
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if ((int32_t)(tim1_ms - next_tick1) >= 0)
    {
      next_tick1 += 200;
      uint8_t btn_raw = (HAL_GPIO_ReadPin(BUTTOM_IN_GPIO_Port, BUTTOM_IN_Pin) == GPIO_PIN_RESET) ? 0 : 1;
      uint8_t btn_volume = (HAL_GPIO_ReadPin(VOLUME_IN_GPIO_Port, VOLUME_IN_Pin) == GPIO_PIN_RESET) ? 0 : 1;

      if (btn_raw != btn_prev)
      {
        if (btn_raw)
        {
          printf(" reset to 0\r\n");
          btn_press_start = 0;
        }
        else
        {

          if (btn_press_start >= 3)
          {
            printf("Long press (%d) \r\n", btn_press_start);
            // HAL_Delay(100);
            HAL_GPIO_WritePin(POWER_OUT_GPIO_Port, POWER_OUT_Pin, GPIO_PIN_RESET); // POWER_OUT = 1
          }
          else
          {
            Sound_Command(0x02);
            printf("Short press (%d) → Angle reset\r\n", btn_press_start);
            //mpu6050_reset_angleY(&mpu);

            if (!mpu6050_begin_angleY(&mpu, /*calmThDps=*/0.8f, /*calib_samples=*/600))
            {
              printf("AngleY begin fail\r\n");
              Error_Handler();
            }
            mpu6050_setCalmThreshold(&mpu, 1.2f); // 현장 노이즈 많으면 올림

            HAL_Delay(50);

            // tim1_ms = 0;
          }
        }
        btn_prev = btn_raw;
      }

      if (btn_volume != btn_vol_prev)
      {
        if (btn_volume)
        {
          printf(" Volume button pressed\r\n");
        }
        else
        {
          printf(" Volume button not pressed\r\n");
        }
        btn_vol_prev = btn_volume;
      }
    }
    if ((int32_t)(tim1_ms - next_tick) >= 0)
    {
      next_tick += 100;

      //----------------------------------------------------
      mpu6050_update_angleY(&mpu);

      float ang = mpu6050_angleY_deg(&mpu);
      float ang360 = mpu6050_angleY_deg360(&mpu);

      // 로그 빈도는 테스트 중만 10ms로, 평소엔 20~50ms 권장 (UART 블로킹 영향↓)
      printf("Y angle: %7.2f deg \r\n", ang);

      //----------------------------------------------------

      /* USER CODE END WHILE */

      /* USER CODE BEGIN 3 */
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
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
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

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
   */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
   */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */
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
  hi2c1.Init.ClockSpeed = 100000;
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
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 7199;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 9;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
}

/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */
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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, POWER_OUT_Pin | STATUS_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, SCKK_Pin | SDATA_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : VOLUME_IN_Pin BUTTOM_IN_Pin */
  GPIO_InitStruct.Pin = VOLUME_IN_Pin | BUTTOM_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : POWER_OUT_Pin STATUS_LED_Pin */
  GPIO_InitStruct.Pin = POWER_OUT_Pin | STATUS_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : SCKK_Pin SDATA_Pin */
  GPIO_InitStruct.Pin = SCKK_Pin | SDATA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void Sound_Command(uint8_t n)
{
  // 시작 전: CLK = LOW, DATA = LOW
  HAL_GPIO_WritePin(SCKK_GPIO_Port, SCKK_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(SDATA_GPIO_Port, SDATA_Pin, GPIO_PIN_RESET);
  HAL_Delay(5); // Start delay (원본 5ms)

  for (uint8_t i = 0; i < 8; i++)
  {
    // 최상위 비트(MSB)부터 전송
    if (n & 0x80)
      HAL_GPIO_WritePin(SDATA_GPIO_Port, SDATA_Pin, GPIO_PIN_SET);
    else
      HAL_GPIO_WritePin(SDATA_GPIO_Port, SDATA_Pin, GPIO_PIN_RESET);

    // setup time
    HAL_Delay(1); // Start delay (원본 5ms)
    // 상승엣지에서 샘플
    HAL_GPIO_WritePin(SCKK_GPIO_Port, SCKK_Pin, GPIO_PIN_SET);
    HAL_Delay(1); // Start delay (원본 5ms)

    // 하강엣지 준비
    HAL_GPIO_WritePin(SCKK_GPIO_Port, SCKK_Pin, GPIO_PIN_RESET);
    HAL_Delay(1); // Start delay (원본 5ms)

    n <<= 1; // 다음 비트로 이동
  }

  // 아이들 상태로 CLK High
  HAL_GPIO_WritePin(SCKK_GPIO_Port, SCKK_Pin, GPIO_PIN_SET);
  HAL_Delay(5); // Tstop (원본 5ms)
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1) // TIM1이 1ms 주기로 들어옴
  {
    tim1_ms++;
    tim1s_ms++;
    if (tim1s_ms > 99)
    {
      tim1s_ms = 0;
      tim100_ms++;
    }
    if (tim100_ms > 9)
    {
      tim100_ms = 0;
      btn_press_start++;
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
