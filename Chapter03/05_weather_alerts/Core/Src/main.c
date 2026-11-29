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
#include <stdbool.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VREF_MV        3300U  /* VDDA on the NUCLEO, in millivolts */
#define ADC_MAX        4095U  /* largest 12-bit reading */
#define NUM_CHANNELS   3U     /* ranks in the scan sequence */
#define TIM3_TICK_HZ   10000U /* 84 MHz / 8400: TIM3 counts every 0.1 ms */
/* Auto-reload value for a period in ms: the counter runs 0..ARR. */
#define PERIOD_TO_ARR(ms)  (((ms) * TIM3_TICK_HZ) / 1000U - 1U)

/* Alerts. Temperatures in tenths of a degree, light in % of full scale. */
#define LIMIT_MIN_X10  200U   /* pot fully down: limit 20.0 C */
#define LIMIT_MAX_X10  400U   /* pot fully up:   limit 40.0 C */
#define HOT_HYST_X10   20U    /* clear "too hot" only 2.0 C below the limit:
                                 more than the ~2 C the LM35 reading jumps */
#define DARK_ON_PCT    20U    /* "too dark" below 20 %FS ... */
#define DARK_OFF_PCT   25U    /* ... and back to normal above 25 %FS */
#define BLINK_MS       250U   /* LD2 half period while an alert is on */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* ADC side, as in project 02. */
volatile uint32_t adc_buf[NUM_CHANNELS];   /* [0] pot, [1] light, [2] LM35 */
volatile uint32_t next_rank = 0;
volatile bool     sequence_ready = false;
volatile uint32_t sequence_tick = 0;       /* HAL_GetTick() when it closed */
volatile uint32_t overruns = 0;

/* UART side: the receive interrupt drops each key here. */
uint8_t           rx_byte;                 /* HAL writes the received byte here */
volatile uint8_t  command = 0;             /* last key, 0 = none waiting */

/* Reading periods offered by + and -, in milliseconds. */
const uint32_t periods_ms[] = { 100, 200, 500, 1000, 2000 };
#define NUM_PERIODS (sizeof(periods_ms) / sizeof(periods_ms[0]))
uint32_t period_index = 3;                 /* start at 1000 ms */

bool csv_mode = false;                     /* false = report, true = CSV */

bool too_hot  = false;                     /* alert states, kept between */
bool too_dark = false;                     /* readings for the hysteresis */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
void print_report(uint32_t tick, const uint32_t raw[]);
void check_alerts(const uint32_t raw[]);
uint32_t limit_x10(uint32_t pot_mv);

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
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  setvbuf(stdout, NULL, _IONBF, 0);   /* each printf() goes out now */

  printf("\r\nWeather alerts: r = read now, + = faster, - = slower, c = CSV\r\n");

  /* Set the starting period here, from the same table + and - use,
     so it does not depend on the Counter Period typed in CubeMX. */
  __HAL_TIM_SET_AUTORELOAD(&htim3, PERIOD_TO_ARR(periods_ms[period_index]));

  /* Wait for the first key in the background. */
  if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  uint32_t raw[NUM_CHANNELS] = { 0 };     /* last complete sequence */
  uint32_t tick = 0;                      /* when that sequence closed */
  uint32_t last_blink = 0;                /* HAL_GetTick() of the last LD2 toggle */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    bool print_now = false;

    if (sequence_ready)
    {
      __disable_irq();
      for (uint32_t i = 0; i < NUM_CHANNELS; i++)
      {
        raw[i] = adc_buf[i];
      }
      tick = sequence_tick;
      sequence_ready = false;
      __enable_irq();
      print_now = true;
    }

    /* Take the key and clear it in one go, with interrupts off, so
       a key that arrives in between is not wiped out. */
    __disable_irq();
    uint8_t key = command;
    command = 0;
    __enable_irq();

    if (key != 0)
    {
      if (key == 'r')
      {
        /* Fake a TIM3 update event: TRGO fires, the ADC scans now,
           and the main loop prints when the sequence closes. */
        HAL_TIM_GenerateEvent(&htim3, TIM_EVENTSOURCE_UPDATE);
      }
      else if (key == 'c')
      {
        csv_mode = !csv_mode;
        if (csv_mode)
        {
          printf("time_ms,temp_c,light_pct_fs,pot_mv\r\n");   /* header row */
        }
      }
      else if (key == '\r' || key == '\n')
      {
        /* The terminal sends these with Enter: nothing to do. */
      }
      else if (key == '+' || key == '-')
      {
        if (key == '+' && period_index > 0)
        {
          period_index--;
        }
        else if (key == '-' && period_index < NUM_PERIODS - 1)
        {
          period_index++;
        }

        /* New period for TIM3. Reset the counter too: if it were
           already past the new, smaller limit, it would count all
           the way to 65535 before the next trigger. */
        __HAL_TIM_SET_AUTORELOAD(&htim3, PERIOD_TO_ARR(periods_ms[period_index]));
        __HAL_TIM_SET_COUNTER(&htim3, 0);
        /* In CSV mode, start messages with # so a spreadsheet
           import can skip them as comments. */
        printf("%speriod %lu ms\r\n", csv_mode ? "# " : "",
               periods_ms[period_index]);
      }
      else
      {
        printf("%skeys: r = read now, + = faster, - = slower, c = CSV\r\n",
               csv_mode ? "# " : "");
      }
    }

    if (print_now)
    {
      print_report(tick, raw);
      check_alerts(raw);
    }

    /* LD2 blinks while any alert is on and stays off otherwise. The
       timing uses HAL_GetTick(), so the loop never waits here. */
    if (too_hot || too_dark)
    {
      uint32_t now = HAL_GetTick();
      if (now - last_blink >= BLINK_MS)
      {
        last_blink = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
      }
    }
    else
    {
      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  htim3.Init.Prescaler = 8400-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 10000-1;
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Turn one sequence into units and print it.
   LM35: 10 mV per degree, so the voltage in mV is also the
   temperature in tenths of a degree (286 mV = 28.6 C). The tenth
   is the resolution, not the accuracy: the LM35 itself is good to
   about 1 degree. Powered from 5 V with no negative supply, it
   reads from +2 C up, so unsigned numbers are enough here.
   Light: the divider gives more volts with more light. The share
   of full scale is good to compare brighter and darker; it is not
   linear and it is not lux.
   Every result is rounded to the nearest whole unit: add half the
   divisor before dividing.
   No %f anywhere: newlib-nano, the C library the project links,
   prints an empty field for it unless float support is enabled. */
void print_report(uint32_t tick, const uint32_t raw[])
{
  uint32_t temp_x10  = (raw[2] * VREF_MV + ADC_MAX / 2U) / ADC_MAX;
  uint32_t light_pct = (raw[1] * 100U + ADC_MAX / 2U) / ADC_MAX;
  uint32_t pot_mv    = (raw[0] * VREF_MV + ADC_MAX / 2U) / ADC_MAX;

  if (csv_mode)
  {
    printf("%lu,%lu.%lu,%lu,%lu\r\n",
           tick, temp_x10 / 10U, temp_x10 % 10U, light_pct, pot_mv);
  }
  else
  {
    uint32_t lim = limit_x10(pot_mv);
    printf("%5lu.%lu s   temp %2lu.%lu C (limit %2lu.%lu)   light %3lu %%FS\r\n",
           tick / 1000U, (tick % 1000U) / 100U,
           temp_x10 / 10U, temp_x10 % 10U, lim / 10U, lim % 10U,
           light_pct);
  }
}

/* Map the potentiometer (0 to 3300 mV) to the "too hot" limit,
   20.0 to 40.0 C, in tenths of a degree. */
uint32_t limit_x10(uint32_t pot_mv)
{
  return LIMIT_MIN_X10 + (pot_mv * (LIMIT_MAX_X10 - LIMIT_MIN_X10)) / VREF_MV;
}

/* Update both alerts from one sequence, with hysteresis: an alert
   switches on at one threshold and off at another, so noise around
   a single threshold cannot make it flicker. Print only changes. */
void check_alerts(const uint32_t raw[])
{
  uint32_t temp_x10  = (raw[2] * VREF_MV + ADC_MAX / 2U) / ADC_MAX;
  uint32_t light_pct = (raw[1] * 100U + ADC_MAX / 2U) / ADC_MAX;
  uint32_t pot_mv    = (raw[0] * VREF_MV + ADC_MAX / 2U) / ADC_MAX;
  uint32_t lim       = limit_x10(pot_mv);
  const char *tag    = csv_mode ? "# " : "";

  if (!too_hot && temp_x10 > lim)
  {
    too_hot = true;
    printf("%sALERT too hot: %lu.%lu C > %lu.%lu C\r\n", tag,
           temp_x10 / 10U, temp_x10 % 10U, lim / 10U, lim % 10U);
  }
  /* temp + HYST < lim, not temp < lim - HYST: with unsigned numbers
     a subtraction that goes below zero wraps to a huge value. */
  else if (too_hot && temp_x10 + HOT_HYST_X10 < lim)
  {
    too_hot = false;
    printf("%sclear: %lu.%lu C < %lu.%lu C\r\n", tag,
           temp_x10 / 10U, temp_x10 % 10U,
           (lim - HOT_HYST_X10) / 10U, (lim - HOT_HYST_X10) % 10U);
  }

  if (!too_dark && light_pct < DARK_ON_PCT)
  {
    too_dark = true;
    printf("%sALERT too dark: light %lu %%FS\r\n", tag, light_pct);
  }
  else if (too_dark && light_pct > DARK_OFF_PCT)
  {
    too_dark = false;
    printf("%sclear: light is back\r\n", tag);
  }
}

/* ADC end of conversion: one call per rank, as in project 02. */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  static uint32_t last_eoc = 0;

  if (hadc->Instance == ADC1)
  {
    uint32_t now = HAL_GetTick();
    if ((now - last_eoc) > 50U || next_rank >= NUM_CHANNELS)
    {
      next_rank = 0;
    }
    last_eoc = now;

    adc_buf[next_rank] = HAL_ADC_GetValue(hadc);
    next_rank++;
    if (next_rank == NUM_CHANNELS)
    {
      next_rank = 0;
      sequence_tick = HAL_GetTick();
      sequence_ready = true;
    }
  }
}

/* ADC overrun, as in project 02. */
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    overruns++;
    next_rank = 0;
    HAL_ADC_Stop_IT(hadc);
    HAL_ADC_Start_IT(hadc);
  }
}

/* One byte arrived on USART2. Hand it to the main loop and wait for
   the next one: HAL_UART_Receive_IT() listens for one byte only. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    command = rx_byte;
    HAL_UART_Receive_IT(huart, &rx_byte, 1);
  }
}

/* Receive error (a byte overwritten before it was read, noise, a
   framing error). If the HAL had to stop the reception, start it
   again; if it is still running, this call just returns HAL_BUSY. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    HAL_UART_Receive_IT(huart, &rx_byte, 1);
  }
}

/* printf() ends up here one character at a time. */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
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
