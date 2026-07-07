/*
 * rtc.c - RTC 实时时钟驱动实现
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 初始化RTC实时时钟，提供日期时间
 *       用于OLED显示时间、追光模块夜间模式判断
 * 配置:
 *   时钟源: LSI(低速内部振荡器, 约32KHz)
 *   格式: BCD格式, 24小时制
 *   预分频: 异步127 + 同步255 → 1Hz (32KHz/(127+1)/(255+1)=1Hz)
 *   默认时间: 2026-06-01 15:30:00
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    rtc.c
  * @brief   This file provides code for the configuration
  *          of the RTC instances.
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
#include "rtc.h"                 // RTC头文件: 声明hrtc句柄和MX_RTC_Init函数

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

RTC_HandleTypeDef hrtc;          // RTC句柄(全局变量，main.c和solar_tracker.c中extern引用)

/* RTC init function */
void MX_RTC_Init(void)           // RTC初始化: 由CubeMX生成，在main.c中调用
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  RTC_PrivilegeStateTypeDef privilegeState = {0};      // RTC特权状态结构体
  RTC_TimeTypeDef sTime = {0};                         // RTC时间结构体(时/分/秒)
  RTC_DateTypeDef sDate = {0};                         // RTC日期结构体(年/月/日/星期)

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /* 初始化RTC基本配置: 24小时制, LSI时钟源, 异步127+同步255=1Hz */
  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;                                              // RTC实例
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;                         // 24小时制(0~23)
  hrtc.Init.AsynchPrediv = 127;                                     // 异步预分频: 127+1=128分频
  hrtc.Init.SynchPrediv = 255;                                      // 同步预分频: 255+1=256分频
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;                            // RTC输出: 禁用
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;                    // 输出重映射: 无
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;              // 输出极性: 高电平有效
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;                 // 输出类型: 开漏
  hrtc.Init.OutPutPullUp = RTC_OUTPUT_PULLUP_NONE;                  // 输出上拉: 无
  hrtc.Init.BinMode = RTC_BINARY_NONE;                              // 使用BCD格式(非二进制)
  if (HAL_RTC_Init(&hrtc) != HAL_OK)                                // 初始化RTC
  {
    Error_Handler();                // 初始化失败→停机
  }
  /* 设置RTC为非特权模式: 普通用户模式可访问 */
  privilegeState.rtcPrivilegeFull = RTC_PRIVILEGE_FULL_NO;          // 非完全特权
  privilegeState.backupRegisterPrivZone = RTC_PRIVILEGE_BKUP_ZONE_NONE;  // 备份域无特权分区
  privilegeState.backupRegisterStartZone2 = RTC_BKP_DR0;            // 特权区2起始寄存器
  privilegeState.backupRegisterStartZone3 = RTC_BKP_DR0;            // 特权区3起始寄存器
  if (HAL_RTCEx_PrivilegeModeSet(&hrtc, &privilegeState) != HAL_OK) // 设置特权模式
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Check_RTC_BKUP */

  /* USER CODE END Check_RTC_BKUP */

  /* 设置RTC时间和日期: 2026-06-01 15:30:00 (BCD格式) */
  /** Initialize RTC and set the Time and Date
  */
  sTime.Hours = 0x15;                                    // 小时: 0x15=15(BCD格式)
  sTime.Minutes = 0x30;                                  // 分钟: 0x30=30
  sTime.Seconds = 0x0;                                   // 秒: 0x00=0
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;        // 夏令时: 无
  sTime.StoreOperation = RTC_STOREOPERATION_RESET;       // 存储操作: 立即写入
  if (HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BCD) != HAL_OK)  // 写入RTC时间
  {
    Error_Handler();
  }
  sDate.WeekDay = RTC_WEEKDAY_SUNDAY;                    // 星期: 周日
  sDate.Month = RTC_MONTH_JUNE;                          // 月份: 6月
  sDate.Date = 0x1;                                      // 日期: 1号(BCD格式)
  sDate.Year = 0x26;                                     // 年份: 0x26=2026年(BCD格式)

  if (HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BCD) != HAL_OK)  // 写入RTC日期
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/* HAL_RTC_MspInit: RTC底层硬件初始化(时钟使能)，由HAL_RTC_Init内部自动调用 */
void HAL_RTC_MspInit(RTC_HandleTypeDef* rtcHandle)
{

  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};          // 外设时钟初始化结构体
  if(rtcHandle->Instance==RTC)                           // 仅处理RTC实例
  {
  /* USER CODE BEGIN RTC_MspInit 0 */

  /* USER CODE END RTC_MspInit 0 */

  /* 初始化RTC外设时钟: 时钟源=LSI(低速内部振荡器, 约32KHz) */
  /** Initializes the peripherals clock
  */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_RTC;      // 选择RTC时钟
    PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;      // 时钟源: LSI
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)     // 应用时钟配置
    {
      Error_Handler();
    }

    /* RTC clock enable */
    __HAL_RCC_RTC_ENABLE();                              // 使能RTC核心时钟
    __HAL_RCC_RTCAPB_CLK_ENABLE();                       // 使能RTC APB总线时钟(寄存器访问)
    __HAL_RCC_RTCAPB_CLKAM_ENABLE();                     // 使能RTC APB自主模式时钟(低功耗访问)
  /* USER CODE BEGIN RTC_MspInit 1 */

  /* USER CODE END RTC_MspInit 1 */
  }
}

/* HAL_RTC_MspDeInit: RTC底层硬件去初始化，在HAL_RTC_DeInit内部自动调用 */
void HAL_RTC_MspDeInit(RTC_HandleTypeDef* rtcHandle)
{

  if(rtcHandle->Instance==RTC)                           // 仅处理RTC实例
  {
  /* USER CODE BEGIN RTC_MspDeInit 0 */

  /* USER CODE END RTC_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_RTC_DISABLE();                             // 禁用RTC核心时钟
    __HAL_RCC_RTCAPB_CLK_DISABLE();                      // 禁用RTC APB总线时钟
    __HAL_RCC_RTCAPB_CLKAM_DISABLE();                    // 禁用RTC APB自主模式时钟
  /* USER CODE BEGIN RTC_MspDeInit 1 */

  /* USER CODE END RTC_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */