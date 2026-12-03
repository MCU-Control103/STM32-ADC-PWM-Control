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
/**
 * 04_ADC_DMA_TimTrigger  —  [계층: HAL]  타이머 트리거 + ADC 스캔 + DMA 원형 저장
 *
 * 동작 (CPU 개입 없이 정확한 주기로 샘플링)
 *   TIM3 업데이트 이벤트(1kHz) --TRGO--> ADC1 외부 트리거 --> CH0(PA0), CH1(PA1) 2채널 스캔 변환
 *   --> DMA1 채널1 이 결과를 adc_buf[] 에 원형(circular)으로 저장
 *   --> 버퍼 절반(HT)/끝(TC)마다 콜백 -> 평균 계산. 1초마다 UART 출력.
 *
 * 왜 타이머 트리거인가: 소프트웨어 시작/연속 변환은 샘플 간격이 흔들리거나 변환시간에 좌우된다.
 *   TRGO 트리거는 샘플링 주파수(1kHz)가 타이머로 정확히 정해져 FFT/필터 같은 신호처리에 적합하다.
 *
 * 핀: PA0(A0), PA1(A1)에 가변저항 또는 0~3.3V 신호 연결 (미연결 시 플로팅 값이 나온다)
 *
 * 하드웨어 대응 (RM0008)
 *   TIM3->CR2.MMS = 010 (TRGO = 업데이트 이벤트)
 *   ADC1->CR2: EXTSEL = 100 (TIM3_TRGO), EXTTRIG = 1, DMA = 1, ADON, (CONT = 0)
 *   ADC1->CR1.SCAN = 1, ADC1->SQR1.L = 1 (변환 2개), SQR3 = {CH0, CH1}, SMPR2 = 55.5 사이클
 *   ADC 클럭 = PCLK2(64MHz)/6 = 10.67MHz (최대 14MHz)
 *   DMA1_Channel1: 주변장치->메모리, 반워드, 원형, HT/TC 인터럽트
 *
 * ISR vs 콜백
 *   DMA1_Channel1_IRQHandler (stm32f1xx_it.c, 진짜 ISR) -> HAL_DMA_IRQHandler()
 *     -> HAL_ADC_ConvHalfCpltCallback() / HAL_ADC_ConvCpltCallback() (이 파일)
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define N_CH 1
#define N_SCAN 32                   /* 절반 버퍼당 스캔 횟수 (1kHz -> 32ms) */
#define BUF_LEN (N_CH * N_SCAN * 2) /* 2 (절반) x 32 스캔 x 2 채널 = 128 반워드 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint16_t adc_buf[BUF_LEN];
static volatile uint32_t avg_ch[N_CH];
static volatile uint32_t half_events, full_events;

static volatile uint8_t auto_mode = 1;
static volatile uint32_t manual_duty = 50;
static volatile uint32_t limit_mv = 2500;

static char rx_buf[64];
static uint8_t rx_index = 0;
static uint8_t uart_rx_byte;
static uint8_t uart_rx_ring[128];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;
static volatile uint8_t uart_rx_error = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 절반 버퍼(offset 부터 N_CH*N_SCAN 개)의 채널별 평균. ISR 문맥에서 호출되므로 짧게 */
static void process_half(const uint16_t *p)
{
  uint32_t sum = 0;

  for (uint32_t i = 0; i < N_SCAN; i++)
  {
    sum += p[i];
  }
  avg_ch[0] = sum / N_SCAN;
  uint32_t mv = (avg_ch[0] * 3300U) / 4095U;
  uint32_t pwm;
  if (auto_mode == 1)
  {
    pwm = (avg_ch[0] * 3600U) / 4095U;
  }
  else
  {
    pwm = (manual_duty * 3600U) / 100U;
  }
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm);
  if (mv >= limit_mv)
  {
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
  }
}

static void uart_print(const char *s)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)s,
                    strlen(s), 100);
}

static void process_command(char *cmd)

{
  uart_print(cmd);
  uart_print("\r\n");
  char reply[128];
  char *end;
  long value;

  if (strcmp(cmd, "AUTO") == 0)
  {
    auto_mode = 1;
    uart_print("OK: AUTO MODE\r\n");
  }
  else if (strncmp(cmd, "PWM ", 4) == 0)
  {
    value = strtol(cmd + 4, &end, 10);

    if (end != cmd + 4 && *end == '\0' && value >= 0 && value <= 100)
    {
      manual_duty = (uint32_t)value;
      auto_mode = 0;
      uart_print("OK: MANUAL PWM\r\n");
    }
    else
    {
      uart_print("ERROR: PWM 0~100\r\n");
    }
  }
  else if (strncmp(cmd, "LIMIT ", 6) == 0)
  {
    value = strtol(cmd + 6, &end, 10);

    if (end != cmd + 6 && *end == '\0' && value >= 0 && value <= 3300)
    {
      limit_mv = (uint32_t)value;
      uart_print("OK: LIMIT UPDATED\r\n");
    }
    else
    {
      uart_print("ERROR: LIMIT 0~3300\r\n");
    }
  }
  else if (strcmp(cmd, "STATUS") == 0)
  {
    uint32_t adc = avg_ch[0];
    uint32_t mv = adc * 3300U / 4095U;
    uint32_t duty = auto_mode ? adc * 100U / 4095U : manual_duty;

    snprintf(reply, sizeof(reply),
             "Mode=%s Voltage=%lu mV Duty=%lu%% Limit=%lu mV Warning=%s\r\n",
             auto_mode ? "AUTO" : "MANUAL",
             (unsigned long)mv,
             (unsigned long)duty,
             (unsigned long)limit_mv,
             mv >= limit_mv ? "ON" : "OFF");

    uart_print(reply);
  }
  else if (strcmp(cmd, "HELP") == 0)
  {
    uart_print("AUTO | PWM 0~100 | LIMIT 0~3300 | STATUS | HELP\r\n");
  }
  else
  {
    uart_print("ERROR: UNKNOWN COMMAND\r\n");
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
  char msg[96];
  uint32_t last_h = 0, last_f = 0;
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
    Error_Handler(); /* ADC1->CR2.CAL */
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, BUF_LEN) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
    Error_Handler();

  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);

  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  uart_print("\r\nSTM32 ADC-PWM Control System\r\n");
  uart_print("Type HELP for commands.\r\n");

  uint32_t last_report = HAL_GetTick();
  uint8_t rx_char;
  if (HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1) != HAL_OK)
  {
    Error_Handler();
  }
  uint8_t rx_overflow = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (uart_rx_error)
    {
      HAL_NVIC_DisableIRQ(USART2_IRQn);

      HAL_UART_AbortReceive(&huart2);
      __HAL_UART_CLEAR_OREFLAG(&huart2);

      rx_tail = rx_head;
      rx_index = 0;
      rx_overflow = 0;
      uart_rx_error = 0;

      if (HAL_UART_Receive_IT(&huart2,
                              &uart_rx_byte, 1) != HAL_OK)
      {
        uart_rx_error = 1;
      }

      HAL_NVIC_EnableIRQ(USART2_IRQn);

      uart_print("ERROR: RX RECOVERY\r\n");
    }

    while (rx_tail != rx_head)
    {
      rx_char = uart_rx_ring[rx_tail];
      rx_tail = (rx_tail + 1U) % 128U;
      if (rx_char == '\r' || rx_char == '\n')
      {
        if (rx_overflow)
        {
          uart_print("ERROR: COMMAND TOO LONG\r\n");
        }
        else if (rx_index > 0)
        {
          rx_buf[rx_index] = '\0';
          process_command(rx_buf);
        }

        rx_index = 0;
        rx_overflow = 0;
      }
      else if (!rx_overflow)
      {
        if (rx_index < sizeof(rx_buf) - 1)
        {
          rx_buf[rx_index++] = rx_char;
        }
        else
        {
          rx_overflow = 1;
        }
      }
    }

    if (HAL_GetTick() - last_report >= 1000U)
    {
      last_report = HAL_GetTick();

      uint32_t adc = avg_ch[0];
      uint32_t mv = adc * 3300U / 4095U;

      uint32_t duty = auto_mode ? adc * 100U / 4095U : manual_duty;

      uint32_t h = half_events;
      uint32_t f = full_events;

      int n = snprintf(msg, sizeof(msg),
                       "ADC=%lu Voltage=%lu mV Duty=%lu%% Warning=%s DMA=%lu\r\n",
                       (unsigned long)adc,
                       (unsigned long)mv,
                       (unsigned long)duty,
                       mv >= limit_mv ? "ON" : "OFF",
                       (unsigned long)((h - last_h) + (f - last_f)));

      last_h = h;
      last_f = f;

      if (n > 0 && n < sizeof(msg))
      {
        HAL_UART_Transmit(&huart2,
                          (uint8_t *)msg, (uint16_t)n, 100);
      }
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
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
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
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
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
  sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  /* ADC1->CR1.SCAN = 1, CR2.CONT = 0 (트리거 1번 = 스캔 1회), CR2.EXTSEL = 100 (TIM3_TRGO), CR2.EXTTRIG = 1
   * ADC1->SQR1.L = 1 (변환 2개), SQR3 = {CH0, CH1}, SMPR2 = 55.5 사이클
   * CR2.DMA = 1 은 HAL_ADC_Start_DMA() 가 설정한다. ADC 클럭 prescaler (RCC->CFGR.ADCPRE, 64/6 = 10.67MHz) 는 SystemClock_Config() */
  /* USER CODE END ADC1_Init 2 */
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
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 3599;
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
  sConfigOC.Pulse = 1800;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */
  /* TIM3: 64MHz / (PSC+1 = 64) = 1MHz, ARR = 999 -> 1kHz 업데이트 이벤트.
   *   TIM3->PSC = 63, TIM3->ARR = 999, TIM3->CR2.MMS = 010 (업데이트 이벤트 -> TRGO -> ADC1 외부 트리거) */
  /* USER CODE END TIM3_Init 2 */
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
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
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
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SAMPLE_DEBUG_GPIO_Port, SAMPLE_DEBUG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SAMPLE_DEBUG_Pin */
  GPIO_InitStruct.Pin = SAMPLE_DEBUG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SAMPLE_DEBUG_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3)
  {
    HAL_GPIO_TogglePin(SAMPLE_DEBUG_GPIO_Port,
                       SAMPLE_DEBUG_Pin);
  }
}
/* ------------------------------------------------------------------------- */
/* HAL 콜백 (ISR 아님, HAL_DMA_IRQHandler 가 호출)                              */
/* ------------------------------------------------------------------------- */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) /* 앞 절반이 채워짐 (DMA 는 뒤 절반에 쓰는 중) */
{
  if (hadc->Instance == ADC1)
  {
    process_half(&adc_buf[0]);
    half_events++;
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) /* 뒤 절반이 채워짐 (DMA 는 앞 절반으로 되돌아감) */
{
  if (hadc->Instance == ADC1)
  {
    process_half(&adc_buf[BUF_LEN / 2]);
    full_events++;
  }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uint16_t next = (rx_head + 1U) % 128U;

    if (next != rx_tail)
    {
      uart_rx_ring[rx_head] = uart_rx_byte;
      rx_head = next;
    }
    else
    {
      uart_rx_error = 1;
    }

    if (HAL_UART_Receive_IT(&huart2,
                            &uart_rx_byte, 1) != HAL_OK)
    {
      uart_rx_error = 1;
    }
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uart_rx_error = 1;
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
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
