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
#include <stdarg.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define T_INT(v)  ((long)((v) / 10))
#define T_DEC(v)  ((long)((((v) < 0) ? -(v) : (v)) % 10))

#define NCH      2
#define NSMP     50
#define BUF_LEN  (NCH * NSMP)
#define CH_IN0   0
#define CH_CHIP  1

#define PWM_ARR1 400      /* C8: TIM1 ARR 399 (8 MHz / 400 = 20 kHz). 실보드는 3600 */

#define MODE_SENSOR  0
#define MODE_AD2     1
#define AD2_REF      300      /* AD2 입력 기준 온도 30.0C (x10) */
#define BASE_DELAY   1500     /* 센서 모드: 이 시간 뒤 온도를 기준으로 (ms) */
#define BTN_NONE     0
#define BTN_SHORT    1
#define BTN_LONG     2

#define RISE_ON      20       /* +2.0C 이상이면 동작 */
#define RISE_OFF     10       /* +1.0C 이하이면 정지 */
#define RISE_FULL    100      /* +10.0C 에서 최대 */
#define PERIOD_IDLE  2000     /* LD2 주기 (ms) */
#define PERIOD_SLOW  1000
#define PERIOD_FAST  100
#define DUTY_MIN     20

/* ---- Proteus(C8) 전용 시뮬레이션 설정 --------------------------------------
 * Proteus 모델에서는 B1 입력과 ADC 입력이 펌웨어에 반영되지 않아서,
 * 가상 삼각파 입력과 자동 이벤트(모드 전환, IWDG 정지 시험)로 대신한다.
 * 실보드처럼 물리 입력을 쓰려면 아래 SIM_VIRTUAL 줄을 주석 처리한다.
 * (시간 값은 모두 시뮬레이션 시간 기준 ms)
 */
#define SIM_VIRTUAL
#define SIM_VIRTUAL_VIN            /* 가상 삼각파 입력. 주석 처리하면 PA0(ADC)을 실제로 읽는다 (사인 소스 시험용) */
#define SIM_T_SWITCH_MS   2000     /* 이 시간에 AD2 입력 모드로 자동 전환 (B1 짧게 누름 대신) */
#define SIM_T_FREEZE_MS   6000    /* 이 시간에 정지해서 IWDG 리셋 유도 (B1 길게 누름 대신) */
#define SIM_TRI_PERIOD_MS 10000    /* 가상 삼각파 주기 */
#define SIM_VIN_MIN_MV    900      /* 가상 입력 하한 0.90 V */
#define SIM_VIN_MAX_MV    1400     /* 가상 입력 상한 1.40 V */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint16_t adc_buf[BUF_LEN];
static uint8_t  mode = MODE_SENSOR;
static uint32_t mode_t0;
static uint32_t raw_val;
static int32_t  temp_x10, vin_mv, base_t, rise;
static uint8_t  base_ok;
static uint8_t  fan_on;
static uint32_t duty, blink_ms = PERIOD_IDLE;
static uint32_t t_ctrl, t_print, t_led;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
static void MX_IWDG_Init(void);
/* USER CODE BEGIN PFP */
void uart_print(const char *fmt, ...);
static void boot_cause(void);
static void adc_avg(uint32_t avg[NCH]);
static int32_t chip_temp(uint32_t raw);
static int32_t ad2_temp(uint32_t raw);
static void set_duty(uint32_t pct);
static void set_mon(int32_t t_x10);
static int read_button(uint32_t now);
static void switch_mode(uint8_t m, uint32_t now);
static void update_input(uint32_t now);
static void show(void);
static void fan_update(void);
static void freeze(void);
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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
  boot_cause();
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);   /* PA8 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);   /* PA9 */
  set_duty(0);
  set_mon(0);
  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, BUF_LEN);
  HAL_TIM_Base_Start_IT(&htim3);
  uart_print("MODE: TEMP SENSOR (B1 short press = switch)\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  uint32_t now = HAL_GetTick();

#ifdef SIM_VIRTUAL
/* Proteus 전용 자동 이벤트: 버튼 입력이 반영되지 않아서 시간으로 대신 일으킨다 */
static uint8_t sim_stage;
if (sim_stage == 0 && now >= SIM_T_SWITCH_MS) {
    sim_stage = 1;
    switch_mode(MODE_AD2, now);                 /* B1 짧게 누름 대신 */
}
if (sim_stage == 1 && now >= SIM_T_FREEZE_MS) {
    sim_stage = 2;
    freeze();                                   /* B1 길게 누름 대신 */
}
#endif

int ev = read_button(now);
if (ev == BTN_SHORT) {
    switch_mode((mode == MODE_SENSOR) ? MODE_AD2 : MODE_SENSOR, now);
} else if (ev == BTN_LONG) {
    freeze();                   /* 리프레시를 멈춰 IWDG 리셋을 시험 */
}

if (now - t_ctrl >= 100) {
    t_ctrl += 100;
    update_input(now);
    fan_update();               /* 상승분 -> 동작/정지, LD2 주기, 듀티 */
    set_mon(temp_x10);
    HAL_IWDG_Refresh(&hiwdg);   /* 1초 안에 계속 호출해야 함 */
}

/* LD2: 주기의 절반마다 토글 (주기 = 팬 속도 대신) */
if (now - t_led >= blink_ms / 2) {
    t_led = now;
    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
}

if (now - t_print >= (mode == MODE_AD2 ? 200u : 500u)) {
    t_print = now;
    show();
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV2;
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
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_TEMPSENSOR;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Reload = 1249;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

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
  htim1.Init.Period = 399;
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 7;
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
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PB0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void uart_print(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        if (n > (int)sizeof(buf) - 1) { n = (int)sizeof(buf) - 1; }
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 100);
    }
}

static void boot_cause(void)
{
    const char *why;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST))      { why = "IWDG RESET (watchdog)"; }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))  { why = "POWER-ON"; }
    else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  { why = "PIN RESET (B2 button)"; }
    else                                            { why = "OTHER"; }
    uart_print("\r\n=== BOOT: %s ===\r\n", why);
    __HAL_RCC_CLEAR_RESET_FLAGS();
}

static void adc_avg(uint32_t avg[NCH])
{
    uint32_t sum[NCH] = {0};
    for (uint32_t i = 0; i < NSMP; i++) {
        for (uint32_t c = 0; c < NCH; c++) {
            sum[c] += adc_buf[i * NCH + c];
        }
    }
    for (uint32_t c = 0; c < NCH; c++) {
        avg[c] = sum[c] / NSMP;
    }
}

/* T = (1.43V - V) / 4.3mV + 25  (0.1C 단위) */
static int32_t chip_temp(uint32_t raw)
{
    int32_t mv = (int32_t)(raw * 3300UL / 4095UL);
    return ((1430 - mv) * 100) / 43 + 250;
}

/* 0~3.3V -> 0~100C (0.1C 단위) */
static int32_t ad2_temp(uint32_t raw)
{
    return (int32_t)(raw * 1000UL / 4095UL);
}

static void set_duty(uint32_t pct)
{
    if (pct > 100) { pct = 100; }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pct * (PWM_ARR1 / 100));
}

/* 모니터 출력: 0~100C -> 듀티 0~100% (RC 필터 후 0.033V/C) */
static void set_mon(int32_t t_x10)
{
    if (t_x10 < 0)    { t_x10 = 0; }
    if (t_x10 > 1000) { t_x10 = 1000; }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)t_x10 * PWM_ARR1 / 1000);
}

static int read_button(uint32_t now)
{
    static uint8_t last, stable, long_sent;
    static uint32_t t_change, t_press;

    uint8_t s = (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET) ? 1 : 0;
    if (s != last) { last = s; t_change = now; }

    if ((now - t_change) >= 30 && s != stable) {
        stable = s;
        if (stable) {
            t_press = now;
            long_sent = 0;
        } else if (!long_sent) {
            return BTN_SHORT;
        }
    }
    if (stable && !long_sent && (now - t_press) >= 3000) {
        long_sent = 1;
        return BTN_LONG;
    }
    return BTN_NONE;
}

static void switch_mode(uint8_t m, uint32_t now)
{
    mode = m;
    mode_t0 = now;
    base_ok = 0;
    base_t = 0;
    rise = 0; fan_on = 0;
    uart_print("MODE -> %s\r\n", (m == MODE_AD2) ? "AD2 INPUT" : "TEMP SENSOR");
}

/* 선택된 입력 채널만 읽는다. 선택되지 않은 채널 값은 쓰지 않는다. */
static void update_input(uint32_t now)
{
    uint32_t avg[NCH];
    adc_avg(avg);

    if (mode == MODE_AD2) {
#ifdef SIM_VIRTUAL_VIN
        /* Proteus: ADC 입력이 없으므로 0.90~1.40 V 삼각파를 소프트웨어로 만든다 */
        uint32_t ph = now % SIM_TRI_PERIOD_MS;
        uint32_t half = SIM_TRI_PERIOD_MS / 2;
        uint32_t up = (ph < half) ? ph : (SIM_TRI_PERIOD_MS - ph);
        uint32_t mv = SIM_VIN_MIN_MV + (up * (SIM_VIN_MAX_MV - SIM_VIN_MIN_MV)) / half;
        raw_val = mv * 4095UL / 3300UL;
#else
        raw_val  = avg[CH_IN0];
#endif
        temp_x10 = ad2_temp(raw_val);
        vin_mv   = (int32_t)(raw_val * 3300UL / 4095UL);
        base_ok  = 1;
        rise     = temp_x10 - AD2_REF;
    } else {
        raw_val  = avg[CH_CHIP];
        temp_x10 = chip_temp(raw_val);
        vin_mv   = 0;
        if (!base_ok && (now - mode_t0) >= BASE_DELAY) {
            base_t  = temp_x10;
            base_ok = 1;
        }
        rise = base_ok ? (temp_x10 - base_t) : 0;
    }
}

static void fan_update(void)
{
    if (!fan_on && rise >= RISE_ON)  { fan_on = 1; }
    if ( fan_on && rise <= RISE_OFF) { fan_on = 0; }

    if (fan_on) {
        int32_t r = rise;
        if (r < RISE_ON)   { r = RISE_ON; }
        if (r > RISE_FULL) { r = RISE_FULL; }
        int32_t span = RISE_FULL - RISE_ON;
        blink_ms = (uint32_t)(PERIOD_SLOW - ((PERIOD_SLOW - PERIOD_FAST) * (r - RISE_ON)) / span);
        duty     = (uint32_t)(DUTY_MIN + ((100 - DUTY_MIN) * (r - RISE_ON)) / span);
    } else {
        blink_ms = PERIOD_IDLE;
        duty = 0;
    }
    set_duty(duty);
}

static void show(void)
{
    int32_t ra = (rise < 0) ? -rise : rise;
    char sg = (rise < 0) ? '-' : '+';

    if (mode == MODE_AD2) {
        uart_print("[AD2 INPUT] Vin=%ld.%03ldV ADC0=%lu T=%ld.%ldC RISE=%c%ld.%ldC",
                   (long)(vin_mv / 1000), (long)(vin_mv % 1000), (unsigned long)raw_val,
                   T_INT(temp_x10), T_DEC(temp_x10), sg, T_INT(ra), T_DEC(ra));
    } else {
        char b[16];
        if (base_ok) { snprintf(b, sizeof(b), "%ld.%ldC", T_INT(base_t), T_DEC(base_t)); }
        else         { snprintf(b, sizeof(b), "wait"); }
        uart_print("[TEMP SENSOR] Tchip=%ld.%ldC ADC16=%lu BASE=%s RISE=%c%ld.%ldC",
                   T_INT(temp_x10), T_DEC(temp_x10), (unsigned long)raw_val, b,
                   sg, T_INT(ra), T_DEC(ra));
    }
    uart_print(" FAN=%s DUTY=%lu%% LD2=%lums\r\n",
               fan_on ? "ON " : "OFF", (unsigned long)duty, (unsigned long)blink_ms);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_1);   /* 1ms마다 토글 */
    }
}

static void freeze(void)
{
    uart_print("FREEZE! waiting IWDG...\r\n");
    __disable_irq();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);   /* 측정 시작 표시 */
    while (1) { }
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
