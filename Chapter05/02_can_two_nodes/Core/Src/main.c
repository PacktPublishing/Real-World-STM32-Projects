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
#define ID_CAN1        0x101U   /* periodic frame from CAN1 */
#define ID_CAN2        0x102U   /* periodic frame from CAN2 */
#define ID_FILLER      0x010U   /* keeps the bus busy in the test */
#define ID_WINNER      0x200U   /* lower number = higher priority */
#define ID_LOSER       0x300U
#define PERIOD_MS      10U
#define LOG_LEN        8U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint32_t sent[2];               /* acknowledged frames, [0] CAN1, [1] CAN2 */
volatile uint32_t received[2];
uint32_t          no_mailbox[2];
volatile uint32_t log_id[LOG_LEN];       /* order in which frames arrived */
volatile uint32_t log_count = 0;
volatile bool     logging = false;
uint8_t           rx_byte;
volatile uint8_t  command = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static bool send_frame(CAN_HandleTypeDef *hcan, uint32_t id, uint32_t len)
{
  CAN_TxHeaderTypeDef header = { 0 };
  uint8_t  data[8] = { 0 };
  uint32_t mailbox;

  header.StdId = id;
  header.IDE = CAN_ID_STD;
  header.RTR = CAN_RTR_DATA;
  header.DLC = len;
  header.TransmitGlobalTime = DISABLE;

  return HAL_CAN_GetTxMailboxesFreeLevel(hcan) > 0U &&
         HAL_CAN_AddTxMessage(hcan, &header, data, &mailbox) == HAL_OK;
}

/* HAL_CAN_Start() needs to see the bus idle. If RX is held low, for
   example by a wiring mistake, it times out, and only a new
   HAL_CAN_Init() takes the handle out of its error state. */
static bool start_node(CAN_HandleTypeDef *hcan)
{
  if (HAL_CAN_GetState(hcan) == HAL_CAN_STATE_ERROR && HAL_CAN_Init(hcan) != HAL_OK)
  {
    return false;
  }
  if (HAL_CAN_Start(hcan) != HAL_OK ||
      HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING |
                                         CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
  {
    printf("CAN%d did not start: check the wiring and 3V3\r\n",
           (hcan->Instance == CAN1) ? 1 : 2);
    HAL_CAN_Init(hcan);               /* back to a clean stop */
    return false;
  }
  return true;
}

/* TEC and REC are the error counters of the protocol. 96 = warning,
   128 = error passive, TEC above 255 = bus-off. A node that only lacks
   an ACK stops at 128: it goes error passive, never bus-off. */
static void print_status(void)
{
  CAN_HandleTypeDef *node[2] = { &hcan1, &hcan2 };
  uint32_t tx[2], rx[2];

  __disable_irq();                    /* one consistent picture */
  for (uint32_t i = 0; i < 2U; i++)
  {
    tx[i] = sent[i];
    rx[i] = received[i];
  }
  __enable_irq();

  for (uint32_t i = 0; i < 2U; i++)
  {
    uint32_t esr = node[i]->Instance->ESR;
    printf("CAN%lu sent %lu received %lu no-mailbox %lu TEC %lu REC %lu%s%s\r\n",
           i + 1U, tx[i], rx[i], no_mailbox[i],
           (esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos,
           (esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos,
           (esr & CAN_ESR_EPVF) ? " ERROR-PASSIVE" : "",
           (esr & CAN_ESR_BOFF) ? " BUS-OFF" : "");
  }
}

/* Both nodes must want the bus at the same instant. CAN1 first sends a
   long frame; while it is on the wire, each node queues one more. When
   the bus goes idle both start together and the lower ID wins, even
   though the higher one was queued first. Run it both ways: the ID
   decides, not the node. Both nodes must be error active. */
static void arbitration_test(CAN_HandleTypeDef *loser, CAN_HandleTypeDef *winner)
{
  HAL_Delay(5);                       /* let the periodic frames finish */
  log_count = 0;
  logging = true;
  bool ok = send_frame(&hcan1, ID_FILLER, 8);
  ok = send_frame(loser, ID_LOSER, 2) && ok;
  ok = send_frame(winner, ID_WINNER, 2) && ok;
  HAL_Delay(5);
  logging = false;

  printf("CAN%d queues 0x%03X, then CAN%d 0x%03X%s   arrived:",
         (loser->Instance == CAN1) ? 1 : 2, ID_LOSER,
         (winner->Instance == CAN1) ? 1 : 2, ID_WINNER, ok ? "" : " (NOT ALL QUEUED)");
  for (uint32_t i = 0; i < log_count; i++)
  {
    printf(" 0x%03lX", log_id[i]);
  }
  printf("\r\n");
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
  MX_CAN1_Init();
  MX_USART2_UART_Init();
  MX_CAN2_Init();
  /* USER CODE BEGIN 2 */
  setvbuf(stdout, NULL, _IONBF, 0);
  printf("\r\nTwo CAN nodes, 500 kbit/s: a = arbitration, x = CAN2 off/on, r = restart CAN1, s = status\r\n");

  /* The 28 filter banks are shared: 0 to 13 for CAN1, 14 to 27 for
     CAN2. They are all configured through CAN1. Mask 0 = accept all. */
  CAN_FilterTypeDef filter = { 0 };
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = CAN_FILTER_ENABLE;
  filter.SlaveStartFilterBank = 14;
  filter.FilterBank = 0;
  if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) { Error_Handler(); }
  filter.FilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK) { Error_Handler(); }

  bool can1_on = start_node(&hcan1);
  bool can2_on = start_node(&hcan2);
  if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1) != HAL_OK) { Error_Handler(); }

  uint32_t last_send = HAL_GetTick();
  uint32_t last_status = last_send;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    if (now - last_send >= PERIOD_MS)
    {
      last_send = now;
      if (can1_on && !send_frame(&hcan1, ID_CAN1, 8)) { no_mailbox[0]++; }
      if (can2_on && !send_frame(&hcan2, ID_CAN2, 8)) { no_mailbox[1]++; }
    }
    if (now - last_status >= 2000U)
    {
      last_status = now;
      print_status();
    }

    __disable_irq();
    uint8_t key = command;
    command = 0;
    __enable_irq();

    if (key == 'a')
    {
      if (can1_on && can2_on)
      {
        arbitration_test(&hcan1, &hcan2);
        arbitration_test(&hcan2, &hcan1);
      }
      else
      {
        printf("both nodes must be on\r\n");
      }
    }
    else if (key == 'x')
    {
      /* With CAN2 stopped nobody acknowledges CAN1. It keeps retrying
         the frames in its three mailboxes, and these old frames go out
         as soon as CAN2 is back. */
      if (can2_on)
      {
        if (HAL_CAN_Stop(&hcan2) != HAL_OK) { Error_Handler(); }
        can2_on = false;
      }
      else
      {
        can2_on = start_node(&hcan2);
      }
      printf("CAN2 %s\r\n", can2_on ? "on" : "off");
    }
    else if (key == 'r')
    {
      /* Leaving bus-off takes a stop and a start. */
      if (can1_on && HAL_CAN_Stop(&hcan1) != HAL_OK) { Error_Handler(); }
      can1_on = start_node(&hcan1);
      printf("CAN1 %s\r\n", can1_on ? "restarted" : "off");
    }
    else if (key == 's')
    {
      print_status();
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
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief CAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 6;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = DISABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = ENABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  /* USER CODE END CAN2_Init 2 */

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
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef header;
  uint8_t data[8];

  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) == HAL_OK &&
      header.IDE == CAN_ID_STD)
  {
    if (logging)
    {
      if (log_count < LOG_LEN)
      {
        log_id[log_count] = header.StdId;
        log_count++;
      }
    }
    else
    {
      received[(hcan->Instance == CAN1) ? 0 : 1]++;
    }
  }
}

/* A mailbox became empty because its frame was sent and acknowledged.
   The HAL has one callback per mailbox. */
static void count_sent(CAN_HandleTypeDef *hcan)
{
  if (!logging)
  {
    sent[(hcan->Instance == CAN1) ? 0 : 1]++;
  }
}
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) { count_sent(hcan); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) { count_sent(hcan); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) { count_sent(hcan); }

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    if (rx_byte != '\r' && rx_byte != '\n')   /* sent with Enter */
    {
      command = rx_byte;
    }
    HAL_UART_Receive_IT(huart, &rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    HAL_UART_Receive_IT(huart, &rx_byte, 1);
  }
}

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
