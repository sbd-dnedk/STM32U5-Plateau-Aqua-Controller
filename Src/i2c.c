/*
 * i2c.c - I2C1 驱动实现
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 初始化I2C1外设，用于SSD1306 OLED显示屏通信
 *       I2C1: SCL=PB6, SDA=PB7 (复用功能AF4)
6: * 配置: 主机模式, 400KHz Fast Mode, 7位地址
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.c
  * @brief   This file provides code for the configuration
  *          of the I2C instances.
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
#include "i2c.h"                 // I2C头文件: 声明hi2c1句柄和MX_I2C1_Init函数

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

I2C_HandleTypeDef hi2c1;         // I2C1句柄(全局变量，oled.c中通过extern引用)

/* I2C1 init function */
void MX_I2C1_Init(void)          // I2C1初始化: 由CubeMX生成，在main.c中调用
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;                                          // I2C实例: I2C1外设
  hi2c1.Init.Timing = 0x00F07BFF;                                 /* 时序寄存器: 400KHz Fast Mode */
  hi2c1.Init.OwnAddress1 = 120;                                   // 本机地址1: 120(主机模式下仅占位)
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;            // 寻址模式: 7位地址
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;           // 双地址: 禁用
  hi2c1.Init.OwnAddress2 = 0;                                     // 本机地址2: 0(禁用双地址时无效)
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;                   // 地址2掩码: 无
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;           // 通用呼叫: 禁用
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;               // 时钟拉伸: 启用(允许从机拉低SCL)
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)                             // 初始化I2C1
  {
    Error_Handler();              // 初始化失败→停机
  }

  /* 配置模拟滤波器: 滤除总线噪声毛刺 */
  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /* 配置数字滤波器: 0=禁用(由模拟滤波处理噪声) */
  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/* HAL_I2C_MspInit: I2C1底层硬件初始化(GPIO引脚+时钟)，由HAL_I2C_Init内部自动调用 */
void HAL_I2C_MspInit(I2C_HandleTypeDef* i2cHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};             // GPIO初始化结构体
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};       // 外设时钟初始化结构体
  if(i2cHandle->Instance==I2C1)                       // 仅处理I2C1实例
  {
  /* USER CODE BEGIN I2C1_MspInit 0 */

  /* USER CODE END I2C1_MspInit 0 */

  /* 初始化I2C1外设时钟: 时钟源=PCLK1(APB1总线时钟) */
  /** Initializes the peripherals clock
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_I2C1;          // 选择I2C1时钟
    PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_PCLK1;       // 时钟源: PCLK1
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)          // 应用时钟配置
    {
      Error_Handler();
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();                     // 使能GPIOB时钟(I2C1的SCL/SDA在PB6/PB7)
    /* I2C1 GPIO配置: PB6=SCL(时钟线), PB7=SDA(数据线), 复用开漏输出 */
    /**I2C1 GPIO Configuration
    PB6     ------> I2C1_SCL
    PB7     ------> I2C1_SDA
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;       // PB6 + PB7
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;            // 复用开漏输出(I2C协议要求)
    GPIO_InitStruct.Pull = GPIO_NOPULL;                // 无上下拉(依赖外部上拉电阻)
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;       // 低速(400KHz I2C不需要高速)
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;         // 复用功能AF4=I2C1
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);            // 应用GPIO配置

    /* I2C1 clock enable */
    __HAL_RCC_I2C1_CLK_ENABLE();                       // 使能I2C1外设时钟
  /* USER CODE BEGIN I2C1_MspInit 1 */

  /* USER CODE END I2C1_MspInit 1 */
  }
}

/* HAL_I2C_MspDeInit: I2C1底层硬件去初始化，在HAL_I2C_DeInit内部自动调用 */
void HAL_I2C_MspDeInit(I2C_HandleTypeDef* i2cHandle)
{

  if(i2cHandle->Instance==I2C1)                       // 仅处理I2C1实例
  {
  /* USER CODE BEGIN I2C1_MspDeInit 0 */

  /* USER CODE END I2C1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_I2C1_CLK_DISABLE();                      // 禁用I2C1外设时钟

    /* 释放I2C1 GPIO引脚: PB6(SCL)和PB7(SDA)恢复默认状态 */
    /**I2C1 GPIO Configuration
    PB6     ------> I2C1_SCL
    PB7     ------> I2C1_SDA
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6);                // 释放PB6

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_7);                // 释放PB7

  /* USER CODE BEGIN I2C1_MspDeInit 1 */

  /* USER CODE END I2C1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */