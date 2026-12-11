/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    usart.c
 * @brief   This file provides code for the configuration
 *          of the USART instances.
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
#include "usart.h"

/* USER CODE BEGIN 0 */
#include "app_usart.h"
#include "ringbuffer.h"
#include <stdio.h>

// 串口接收缓冲区
uint8_t g_ucRxData[FRAME_TOTAL_LEN] = {0};

/* zxr: 串口命令通道状态。接收改为单字节进行，主循环按行消费；原有 9 字节帧缓冲保留不动。 */
static uint8_t s_ucUartRxByte;         // [运行] 单字节接收暂存
volatile uint8_t g_ucUartCmdReady = 0; // [运行] 1=有一行命令待主循环消费
char g_sUartCmdLine[32];               // [运行] 已接收的命令行（不含回车换行）
uint8_t g_ucUartCmdLen = 0;            // [运行] 当前命令行长度
volatile uint32_t g_unUartRxCount = 0; // [观测] 累计收到的字节数（确认接收链路是否工作）
/* USER CODE END 0 */

UART_HandleTypeDef huart1;

/* USART1 init function */

void MX_USART1_UART_Init(void)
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
    huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart1) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
    {
        Error_Handler();
    }
    /* USER CODE BEGIN USART1_Init 2 */
    HAL_UART_Receive_IT(&huart1, &s_ucUartRxByte, 1U); // 单字节中断接收，供命令行逐字符组帧
    /* USER CODE END USART1_Init 2 */
}

void HAL_UART_MspInit(UART_HandleTypeDef *uartHandle)
{

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
    if (uartHandle->Instance == USART1)
    {
        /* USER CODE BEGIN USART1_MspInit 0 */

        /* USER CODE END USART1_MspInit 0 */

        /** Initializes the peripherals clock
         */
        PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART1;
        PeriphClkInitStruct.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;
        if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
        {
            Error_Handler();
        }

        /* USART1 clock enable */
        __HAL_RCC_USART1_CLK_ENABLE();

        __HAL_RCC_GPIOA_CLK_ENABLE();
        /**USART1 GPIO Configuration
        PA9     ------> USART1_TX
        PA10     ------> USART1_RX
        */
        GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_10;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        /* USART1 interrupt Init */
        HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
        /* USER CODE BEGIN USART1_MspInit 1 */

        /* USER CODE END USART1_MspInit 1 */
    }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef *uartHandle)
{

    if (uartHandle->Instance == USART1)
    {
        /* USER CODE BEGIN USART1_MspDeInit 0 */

        /* USER CODE END USART1_MspDeInit 0 */
        /* Peripheral clock disable */
        __HAL_RCC_USART1_CLK_DISABLE();

        /**USART1 GPIO Configuration
        PA9     ------> USART1_TX
        PA10     ------> USART1_RX
        */
        HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9 | GPIO_PIN_10);

        /* USART1 interrupt Deinit */
        HAL_NVIC_DisableIRQ(USART1_IRQn);
        /* USER CODE BEGIN USART1_MspDeInit 1 */

        /* USER CODE END USART1_MspDeInit 1 */
    }
}

/* USER CODE BEGIN 1 */
/* zxr: 单字节接收回调。遇回车/换行把当前行标记为待处理，主循环消费后清标志；
 * 只做搬运，不在中断里执行命令，避免影响 1ms 主站周期。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uint8_t ucByte = s_ucUartRxByte;

        g_unUartRxCount++;

        if (ucByte == '\r' || ucByte == '\n')
        {
            if (g_ucUartCmdLen > 0U && g_ucUartCmdReady == 0U)
            {
                g_sUartCmdLine[g_ucUartCmdLen] = '\0';
                g_ucUartCmdReady = 1U;
            }
        }
        else if (g_ucUartCmdLen < (uint8_t)(sizeof(g_sUartCmdLine) - 1U))
        {
            g_sUartCmdLine[g_ucUartCmdLen++] = (char)ucByte;
        }

        HAL_UART_Receive_IT(&huart1, &s_ucUartRxByte, 1U);
    }
}

/******************************************************************************************/
/* 加入以下代码, 支持printf函数, 而不需要选择use MicroLIB */

/* zxr: GCC/Newlib 的 printf 经 syscalls.c 调用此串口输出接口；单独 '\n' 自动补发 '\r'，适配 Windows 串口助手。 */
int __io_putchar(int nChar)
{
    static int s_nLastChar = 0;

    if (nChar == '\n' && s_nLastChar != '\r')
    {
        while ((USART1->ISR & 0X40) == 0)
        {
        }
        USART1->TDR = (uint8_t)'\r';
    }
    while ((USART1->ISR & 0X40) == 0)
    {
    }
    USART1->TDR = (uint8_t)nChar;
    s_nLastChar = nChar;
    return nChar;
}

/******************************************************************************************/
/* USER CODE END 1 */
