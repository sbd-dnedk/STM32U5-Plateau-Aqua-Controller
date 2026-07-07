/*
 * adc.c - ADC1配置实现 (12位分辨率，单通道扫描模式)
 *
 * 传感器ADC通道:
 *   PC0 → ADC1_IN1 → pH值 (PH-4502C)
 *   PC2 → ADC1_IN3 → 浊度 (TS-300B)
 *   PA1 → ADC1_IN6 → 水位 (水位传感器)
 *
 * 注意: PC3(右光敏模块)不在此处配置，它在solar_tracker.c中配置为数字输入
 *
 * ADC时钟: 来自HSI，异步二分频
 * 采样策略: 主循环中每次动态切换通道，单次转换模式
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.c
  * @brief   This file provides code for the configuration
  *          of the ADC instances.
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
#include "adc.h"              /* ADC头文件 */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

ADC_HandleTypeDef hadc1;       /* ADC1句柄(全局变量，main.c中通过extern引用) */

/* ADC1初始化函数: 配置12位分辨率，单次转换模式 */
void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};     /* ADC通道配置结构体 */

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;                              /* ADC实例: ADC1 */
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV2;    /* 时钟预分频: 异步÷2 */
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;          /* 分辨率: 12位 (0~4095) */
  hadc1.Init.GainCompensation = 0;                     /* 增益补偿: 无 */
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;          /* 数据对齐: 右对齐 */
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;          /* 扫描模式: 禁用(单通道) */
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;       /* 转换结束选择: 单次转换结束 */
  hadc1.Init.LowPowerAutoWait = DISABLE;               /* 低功耗自动等待: 禁用 */
  hadc1.Init.ContinuousConvMode = DISABLE;             /* 连续转换模式: 禁用(主循环手动触发) */
  hadc1.Init.NbrOfConversion = 1;                      /* 转换通道数: 1 */
  hadc1.Init.DiscontinuousConvMode = DISABLE;          /* 间断模式: 禁用 */
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;    /* 触发源: 软件启动 */
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;  /* 外部触发边沿: 无 */
  hadc1.Init.DMAContinuousRequests = DISABLE;          /* DMA连续请求: 禁用 */
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;  /* 触发频率: 高 */
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;         /* 溢出处理: 保留旧数据 */
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;     /* 左移位: 无 */
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;  /* 数据管理: 常规数据寄存器 */
  hadc1.Init.OversamplingMode = DISABLE;               /* 过采样: 禁用 */
  if (HAL_ADC_Init(&hadc1) != HAL_OK)                  /* 初始化ADC1 */
  {
    Error_Handler();                /* 初始化失败→停机 */
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;                 /* 默认通道: ADC1_IN1(PC0/pH) */
  sConfig.Rank = ADC_REGULAR_RANK_1;               /* 序列优先级: 第1 */
  sConfig.SamplingTime = ADC_SAMPLETIME_5CYCLE;    /* 采样时间: 5个ADC时钟周期(快速采样) */
  sConfig.SingleDiff = ADC_SINGLE_ENDED;           /* 单端输入模式 */
  sConfig.OffsetNumber = ADC_OFFSET_NONE;           /* 偏移: 无 */
  sConfig.Offset = 0;                              /* 偏移值: 0 */
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)  /* 配置默认通道 */
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/* ADC1 MSP初始化: 配置时钟源和GPIO模拟输入 */
void HAL_ADC_MspInit(ADC_HandleTypeDef* adcHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};           /* GPIO初始化结构体 */
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};     /* 外设时钟初始化结构体 */
  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspInit 0 */

  /* USER CODE END ADC1_MspInit 0 */

  /** Initializes the peripherals clock
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADCDAC;     /* 选择ADC/DAC时钟配置 */
    PeriphClkInit.AdcDacClockSelection = RCC_ADCDACCLKSOURCE_HSI;   /* ADC时钟源: HSI内部高速时钟 */
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)       /* 应用时钟配置 */
    {
      Error_Handler();
    }

    /* ADC1 clock enable */
    __HAL_RCC_ADC12_CLK_ENABLE();                  /* 使能ADC1/2外设时钟 */

    __HAL_RCC_GPIOC_CLK_ENABLE();                  /* 使能GPIOC时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();                  /* 使能GPIOA时钟 */
    /**ADC1 GPIO Configuration
    PC0     ------> ADC1_IN1 (pH)
    PC2     ------> ADC1_IN3 (Turbidity)
    PC3     ------> ADC1_IN4 (Right light sensor DO - digital, not ADC)
    PA1     ------> ADC1_IN6 (Water level)
    */
    GPIO_InitStruct.Pin = PH_4520C_Pin|TS_300B_Pin;  /* PC0(pH) + PC2(浊度) */
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;          /* 模拟输入模式(ADC采集) */
    GPIO_InitStruct.Pull = GPIO_NOPULL;               /* 无上下拉 */
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);           /* 初始化GPIOC模拟引脚 */

    GPIO_InitStruct.Pin = Water_Sensor_Pin;           /* PA1(水位传感器) */
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;          /* 模拟输入模式 */
    GPIO_InitStruct.Pull = GPIO_NOPULL;               /* 无上下拉 */
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);           /* 初始化GPIOA模拟引脚 */

  /* USER CODE BEGIN ADC1_MspInit 1 */

  /* USER CODE END ADC1_MspInit 1 */
  }
}

/* ADC1 MSP去初始化: 禁用时钟，释放GPIO */
void HAL_ADC_MspDeInit(ADC_HandleTypeDef* adcHandle)
{

  if(adcHandle->Instance==ADC1)
  {
  /* USER CODE BEGIN ADC1_MspDeInit 0 */

  /* USER CODE END ADC1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_ADC12_CLK_DISABLE();                   /* 禁用ADC1/2外设时钟 */

    /**ADC1 GPIO Configuration
    PC0     ------> ADC1_IN1 (pH)
    PC2     ------> ADC1_IN3 (Turbidity)
    PC3     ------> ADC1_IN4 (Right light sensor DO - digital, not ADC)
    PA1     ------> ADC1_IN6 (Water level)
    */
    HAL_GPIO_DeInit(GPIOC, PH_4520C_Pin|TS_300B_Pin);  /* 释放PC0和PC2 */
    HAL_GPIO_DeInit(GPIOA, Water_Sensor_Pin);            /* 释放PA1 */

  /* USER CODE BEGIN ADC1_MspDeInit 1 */

  /* USER CODE END ADC1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */