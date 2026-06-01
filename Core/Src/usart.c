/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
#include "usart.h"

/* USER CODE BEGIN 0 */
#include "robot_app.h"

#define USART1_MODE_PACKET_HEAD      (0x33U)
#define USART1_MODE_PACKET_TAIL      (0x34U)
#define USART1_MODE_RX_WAIT_HEAD     (0U)
#define USART1_MODE_RX_WAIT_DATA     (1U)
#define USART1_MODE_RX_WAIT_TAIL     (2U)

static uint8_t usart1_mode_rx_byte = 0U;
static uint8_t usart1_mode_rx_state = USART1_MODE_RX_WAIT_HEAD;
static uint8_t usart1_mode_rx_data = 0U;

/**
 * @brief 重新启动 USART1 单字节接收中断。
 * @param none 无参数。
 * @details USART1 同时用于 printf 发送和模式包接收。接收端采用 1 字节中断方式，
 *          每收到一个字节后在回调中重新调用本函数挂起下一次接收。
 * @retval 无。
 */
static void USART1_ModeRxRestart(void)
{
  (void)HAL_UART_Receive_IT(&huart1, &usart1_mode_rx_byte, 1U);
}

/**
 * @brief 解析 USART1 模式切换数据包。
 * @param data 本次收到的 1 个字节。
 * @details 数据包格式固定为 0x33、模式码、0x34。模式码支持 0x15 到 0x19；
 *          解析到完整数据包后调用 RobotApp_RequestMode()，不会在中断中直接控制电机。
 * @retval 无。
 */
static void USART1_ModeRxParse(uint8_t data)
{
  switch (usart1_mode_rx_state)
  {
    case USART1_MODE_RX_WAIT_HEAD:
      if (data == USART1_MODE_PACKET_HEAD)
      {
        usart1_mode_rx_state = USART1_MODE_RX_WAIT_DATA;
      }
      break;

    case USART1_MODE_RX_WAIT_DATA:
      if (data == USART1_MODE_PACKET_HEAD)
      {
        usart1_mode_rx_state = USART1_MODE_RX_WAIT_DATA;
      }
      else
      {
        usart1_mode_rx_data = data;
        usart1_mode_rx_state = USART1_MODE_RX_WAIT_TAIL;
      }
      break;

    case USART1_MODE_RX_WAIT_TAIL:
      if (data == USART1_MODE_PACKET_TAIL)
      {
        RobotApp_RequestMode(usart1_mode_rx_data);
        usart1_mode_rx_state = USART1_MODE_RX_WAIT_HEAD;
      }
      else if (data == USART1_MODE_PACKET_HEAD)
      {
        usart1_mode_rx_state = USART1_MODE_RX_WAIT_DATA;
      }
      else
      {
        usart1_mode_rx_state = USART1_MODE_RX_WAIT_HEAD;
      }
      break;

    default:
      usart1_mode_rx_state = USART1_MODE_RX_WAIT_HEAD;
      break;
  }
}

/* USER CODE END 0 */

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart6;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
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
  USART1_ModeRxRestart();

  /* USER CODE END USART1_Init 2 */

}
/* USART6 init function */

void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART6)
  {
  /* USER CODE BEGIN USART6_MspInit 0 */

  /* USER CODE END USART6_MspInit 0 */
    /* USART6 clock enable */
    __HAL_RCC_USART6_CLK_ENABLE();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**USART6 GPIO Configuration
    PC6     ------> USART6_TX
    PC7     ------> USART6_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN USART6_MspInit 1 */

  /* USER CODE END USART6_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9|GPIO_PIN_10);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART6)
  {
  /* USER CODE BEGIN USART6_MspDeInit 0 */

  /* USER CODE END USART6_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART6_CLK_DISABLE();

    /**USART6 GPIO Configuration
    PC6     ------> USART6_TX
    PC7     ------> USART6_RX
    */
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_6|GPIO_PIN_7);

  /* USER CODE BEGIN USART6_MspDeInit 1 */

  /* USER CODE END USART6_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
/**
 * @brief UART 接收完成回调函数。
 * @param huart 触发回调的 UART 句柄。
 * @details USART1 每收到一个字节后进入本回调，先喂给模式包解析状态机，再重新开启下一字节
 *          接收中断。其他串口不在这里处理。
 * @retval 无。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    USART1_ModeRxParse(usart1_mode_rx_byte);
    USART1_ModeRxRestart();
  }
}

/**
 * @brief UART 错误回调函数。
 * @param huart 触发错误回调的 UART 句柄。
 * @details 若 USART1 发生溢出、噪声或帧错误，HAL 会停止本次接收。这里复位包解析状态，
 *          并重新开启接收中断，避免一次串口错误后再也收不到模式包。
 * @retval 无。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    usart1_mode_rx_state = USART1_MODE_RX_WAIT_HEAD;
    USART1_ModeRxRestart();
  }
}

/* USER CODE END 1 */
