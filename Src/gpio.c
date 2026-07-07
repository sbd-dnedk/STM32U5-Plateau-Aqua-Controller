/*
 * gpio.c - GPIO引脚配置实现
 *
 * 本工程GPIO引脚分配:
 *   DS18B20(PA0)     = 水温传感器(开漏输出，1-Wire)
 *   Water(PA1)       = 水位传感器(模拟输入，在adc.c中配置)
 *   KY-018(PA5)      = 左光敏模块DO(数字输入，在solar_tracker.c中配置)
 *   Mute(PA6)        = 消音按键(数字输入，在main.c中配置)
 *   Trig(PA4)        = HC-SR04触发脚(推挽输出)
 *   Echo(PB0)        = HC-SR04回波脚(外部中断输入)
 *   BDS300(PB4)      = 舵机PWM(TIM3_CH1，在tim.c中配置)
 *   Buzzer(PB5)      = 蜂鸣器(开漏输出)
 *   PB8/PB13/PB14/PB15 = 显示模式按键(数字输入，在main.c中配置)
 *
 * CubeMX自动生成的配置。CubeMX不会重复配置已在其他文件中配置的引脚。
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h"              /* GPIO头文件 */
#include "keypad.h"            /* 矩阵键盘引脚定义 */
#include "main.h"              /* 编辑按键引脚定义 */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins
     PC14-OSC32_IN (PC14)   ------> RCC_OSC32_IN   (LSE外部低速晶振输入)
     PC15-OSC32_OUT (PC15)   ------> RCC_OSC32_OUT  (LSE外部低速晶振输出)
     PH0-OSC_IN (PH0)        ------> RCC_OSC_IN     (HSE外部高速晶振输入)
     PH1-OSC_OUT (PH1)       ------> RCC_OSC_OUT    (HSE外部高速晶振输出)
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};       /* GPIO初始化结构体 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();                 /* 使能GPIOC时钟 */
  __HAL_RCC_GPIOH_CLK_ENABLE();                 /* 使能GPIOH时钟(晶振引脚) */
  __HAL_RCC_GPIOA_CLK_ENABLE();                 /* 使能GPIOA时钟 */
  __HAL_RCC_GPIOB_CLK_ENABLE();                 /* 使能GPIOB时钟 */

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Trig_GPIO_Port, Trig_Pin, GPIO_PIN_RESET);  /* HC-SR04 Trig引脚默认低电平 */

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);  /* 蜂鸣器引脚默认低电平(不响) */

  /*Configure GPIO pin : DS18B20_Pin (PA0) */
  GPIO_InitStruct.Pin = DS18B20_Pin;            /* 引脚: PA0 */
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;       /* 输入模式(实际由ds18b20.c重新初始化为开漏输出) */
  GPIO_InitStruct.Pull = GPIO_NOPULL;           /* 无上下拉 */
  HAL_GPIO_Init(DS18B20_GPIO_Port, &GPIO_InitStruct);  /* 初始化DS18B20引脚 */

  /*Configure GPIO pin : Trig_Pin (PA4, HC-SR04触发) */
  GPIO_InitStruct.Pin = Trig_Pin;               /* 引脚: PA4 */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;   /* 推挽输出(驱动Trig脉冲) */
  GPIO_InitStruct.Pull = GPIO_NOPULL;           /* 无上下拉 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;  /* 低速(Trig脉冲是ms级) */
  HAL_GPIO_Init(Trig_GPIO_Port, &GPIO_InitStruct);  /* 初始化Trig引脚 */

  /*Configure GPIO pin : Echo_Pin (PB0, HC-SR04回波输入) */
  GPIO_InitStruct.Pin = Echo_Pin;               /* 引脚: PB0 */
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;   /* 上升沿中断输入(检测回波开始) */
  GPIO_InitStruct.Pull = GPIO_NOPULL;           /* 无上下拉 */
  HAL_GPIO_Init(Echo_GPIO_Port, &GPIO_InitStruct);  /* 初始化Echo引脚 */

  /*Configure GPIO pin : BUZZER_Pin (PB5) */
  GPIO_InitStruct.Pin = BUZZER_Pin;             /* 引脚: PB5 */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;   /* 推挽输出(实际由buzzer.c重新初始化为开漏输出) */
  GPIO_InitStruct.Pull = GPIO_NOPULL;           /* 无上下拉 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;  /* 低速 */
  HAL_GPIO_Init(BUZZER_GPIO_Port, &GPIO_InitStruct);  /* 初始化蜂鸣器引脚 */

  /* ============ 3x4矩阵键盘引脚: 行=推挽输出(默认高), 列=输入上拉, 编辑按键=输入上拉 ============ */
  /* 行引脚: 推挽输出, 默认高电平. 扫描时依次将一行拉低, 读列电平判断按键 */
  GPIO_InitStruct.Pin = KEYPAD_ROW1_Pin | KEYPAD_ROW2_Pin | KEYPAD_ROW3_Pin | KEYPAD_ROW4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOC, KEYPAD_ROW1_Pin | KEYPAD_ROW2_Pin | KEYPAD_ROW3_Pin | KEYPAD_ROW4_Pin, GPIO_PIN_SET);

  /* 列引脚: 输入模式, 上拉(行拉低+按键按下→列读到低电平=有键; 否则上拉保持高电平=无键) */
  GPIO_InitStruct.Pin = KEYPAD_COL1_Pin | KEYPAD_COL2_Pin | KEYPAD_COL3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* 编辑按键: 输入模式, 上拉 */
  GPIO_InitStruct.Pin = EDIT_BUTTON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(EDIT_BUTTON_GPIO_Port, &GPIO_InitStruct);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */