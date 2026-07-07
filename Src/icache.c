/*
 * icache.c - 指令缓存(ICACHE)驱动实现
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 初始化ICACHE指令缓存，加速Flash中指令的读取速度
 *       ICACHE是STM32U5系列特有的指令缓存单元
 * 配置: 1路直接映射缓存, 8KB容量, 缓存行128位(16字节)
 * 作用: 命中时从缓存读取指令(零等待)，未命中时从Flash读取并缓存
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    icache.c
  * @brief   This file provides code for the configuration
  *          of the ICACHE instances.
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
#include "icache.h"              // ICACHE头文件: 声明MX_ICACHE_Init函数

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* ICACHE init function */
void MX_ICACHE_Init(void)        // ICACHE初始化: 由CubeMX生成，在main.c中调用
{

  /* USER CODE BEGIN ICACHE_Init 0 */

  /* USER CODE END ICACHE_Init 0 */

  /* USER CODE BEGIN ICACHE_Init 1 */

  /* USER CODE END ICACHE_Init 1 */

  /* 配置ICACHE为1路直接映射模式，然后使能缓存 */
  /** Enable instruction cache in 1-way (direct mapped cache)
  */
  if (HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY) != HAL_OK)  // 配置1路直接映射
  {
    Error_Handler();            // 配置失败→停机
  }
  if (HAL_ICACHE_Enable() != HAL_OK)                    // 使能ICACHE: 开始缓存Flash指令
  {
    Error_Handler();            // 使能失败→停机
  }
  /* USER CODE BEGIN ICACHE_Init 2 */

  /* USER CODE END ICACHE_Init 2 */

}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */