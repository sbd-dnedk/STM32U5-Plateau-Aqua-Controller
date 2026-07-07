/*
 * tim.c - 定时器(TIM3)配置实现
 *
 * TIM3_CH1 → PB4 → BDS300舵机PWM输出
 * 舵机PWM参数: 50Hz(20ms周期), 1MHz定时器时钟(1us/tick)
 *   脉宽 500us~2500us 对应 0°~180°
 *   中立位置: 1500us → 90°
 *
 * 注意: CubeMX生成的默认配置会被 USER CODE 区域覆盖
 *   实际参数: PSC使定时器=1MHz, ARR=19999(20ms周期), CCR由追光模块动态设置
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   This file provides code for the configuration
  *          of the TIM instances.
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
#include "tim.h"            /* 定时器头文件 */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

TIM_HandleTypeDef htim3;        /* TIM3句柄(全局变量，追光模块通过extern引用) */

/* TIM3初始化函数: 配置舵机PWM输出 */
void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};   /* 主模式配置结构体 */
  TIM_OC_InitTypeDef sConfigOC = {0};            /* 输出比较配置结构体 */

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;                                          /* 定时器实例: TIM3 */
  htim3.Init.Prescaler = 0;                                      /* 预分频器(CubeMX默认值，后续覆盖) */
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;                    /* 向上计数模式 */
  htim3.Init.Period = 4294967295;                                 /* 自动重载值(CubeMX默认值，后续覆盖) */
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;              /* 时钟不分频 */
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;   /* 使能自动重载预装载(更新事件时生效) */
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)                         /* 初始化TIM3 PWM */
  {
    Error_Handler();                /* 初始化失败→停机 */
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;             /* 主模式输出触发: 复位 */
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;    /* 主从模式: 禁用 */
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)  /* 配置主从同步 */
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;               /* 输出比较模式: PWM模式1 */
  sConfigOC.Pulse = 0;                              /* 初始脉宽: 0 */
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;        /* 输出极性: 高电平有效 */
  sConfigOC.OCFastMode = TIM_OCFAST_ENABLE;          /* 使能快速比较模式(减少PWM响应延迟) */
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)  /* 配置通道1 */
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* 重新配置TIM3用于舵机: 1MHz(1us/tick), 20ms周期(50Hz) */
  TIM3->PSC = (SystemCoreClock / 1000000) - 1;      /* 预分频器: 160MHz/160=1MHz → 1us/tick */
  TIM3->ARR = 20000 - 1;                            /* 自动重载: 20000-1=19999 → 20ms周期 */
  TIM3->EGR = TIM_EGR_UG;                           /* 生成更新事件，立即应用新参数 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);                      /* MSP后初始化(GPIO复用配置) */

}

/* TIM3 PWM MSP初始化: 使能TIM3时钟 */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef* tim_pwmHandle)
{

  if(tim_pwmHandle->Instance==TIM3)
  {
  /* USER CODE BEGIN TIM3_MspInit 0 */

  /* USER CODE END TIM3_MspInit 0 */
    /* TIM3 clock enable */
    __HAL_RCC_TIM3_CLK_ENABLE();          /* 使能TIM3外设时钟 */
  /* USER CODE BEGIN TIM3_MspInit 1 */

  /* USER CODE END TIM3_MspInit 1 */
  }
}

/* TIM3 MSP后初始化: 配置PB4为TIM3_CH1复用功能输出 */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};       /* GPIO初始化结构体 */
  if(timHandle->Instance==TIM3)
  {
  /* USER CODE BEGIN TIM3_MspPostInit 0 */

  /* USER CODE END TIM3_MspPostInit 0 */

    __HAL_RCC_GPIOB_CLK_ENABLE();               /* 使能GPIOB时钟 */
    /**TIM3 GPIO Configuration
    PB4 (NJTRST)     ------> TIM3_CH1
    */
    GPIO_InitStruct.Pin = BDS300_Pin;            /* 引脚: PB4 */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;       /* 复用推挽输出 */
    GPIO_InitStruct.Pull = GPIO_NOPULL;           /* 无上下拉 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH; /* 高速模式(提高舵机响应) */
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;    /* 复用功能: AF2=TIM3_CH1 */
    HAL_GPIO_Init(BDS300_GPIO_Port, &GPIO_InitStruct);  /* 应用GPIO配置 */

  /* USER CODE BEGIN TIM3_MspPostInit 1 */

  /* USER CODE END TIM3_MspPostInit 1 */
  }

}

/* TIM3 PWM MSP去初始化: 禁用TIM3时钟 */
void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef* tim_pwmHandle)
{

  if(tim_pwmHandle->Instance==TIM3)
  {
  /* USER CODE BEGIN TIM3_MspDeInit 0 */

  /* USER CODE END TIM3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM3_CLK_DISABLE();             /* 禁用TIM3外设时钟 */
  /* USER CODE BEGIN TIM3_MspDeInit 1 */

  /* USER CODE END TIM3_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */