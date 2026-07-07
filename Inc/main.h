/*
 * main.h - 鱼塘多传感器监测系统 主头文件
 *
 * 硬件平台: NUCLEO-U545RE-Q  STM32U545RET6Q  PLL 160MHz
 *
 * 引脚定义:
 *   传感器:
 *     PH-4502C → PC0 (ADC1_IN1)  = pH值
 *     TS-300B  → PC2 (ADC1_IN3)  = 浊度
 *     DS18B20  → PA0 (1-Wire)    = 水温
 *     Water    → PA1 (ADC1_IN6)  = 水位
 *     KY-018   → PA5 (DO, 数字)  = 左光敏模块
 *     右光敏    → PC3 (DO, 数字)  = 右光敏模块
 *   执行器:
 *     BDS300   → PB4 (TIM3_CH1)  = 舵机PWM
 *     Buzzer   → PB5 (开漏)      = 蜂鸣器
 *   HC-SR04超声波:
 *     Trig     → PA4 (推挽输出)  = 触发
 *     Echo     → PB0 (外部中断)  = 回波
 *   按键:
 *     PA6  = 消音
 *     PB8  = 温度显示模式切换
 *     PB13 = 浊度显示模式切换
 *     PB14 = pH显示模式切换
 *     PB15 = 水位显示模式切换
 *
 * 报警阈值定义:
 *   水温:  <8°C 或 >28°C
 *   pH:    <6.5 或 >14.0
 *   水位低: HC-SR04超声波 < 0.50m
 *   水位高: Water Sensor ADC > 2500 (水接触传感器)
 *   浊度:  ADC < 820 (默认)
 *   舵机:  500us~2500us 脉宽范围
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32u5xx_hal.h"       /* STM32U5 HAL库 */

#include "stm32u5xx_nucleo.h"    /* NUCLEO板级支持包(BSP_LED, BSP_PB等) */
#include <stdio.h>               /* 标准输入输出(printf串口调试) */

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);        /* 错误处理函数声明 */

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
/* ============ 传感器引脚定义 ============ */
#define PH_4520C_Pin GPIO_PIN_0        /* pH传感器(PH-4502C)引脚: PC0 */
#define PH_4520C_GPIO_Port GPIOC       /* pH传感器端口: GPIOC */
#define TS_300B_Pin GPIO_PIN_2         /* 浊度传感器(TS-300B)引脚: PC2 */
#define TS_300B_GPIO_Port GPIOC        /* 浊度传感器端口: GPIOC */
#define DS18B20_Pin GPIO_PIN_0         /* 水温传感器(DS18B20)引脚: PA0 */
#define DS18B20_GPIO_Port GPIOA        /* 水温传感器端口: GPIOA */
#define Water_Sensor_Pin GPIO_PIN_1    /* 水位传感器引脚: PA1 */
#define Water_Sensor_GPIO_Port GPIOA   /* 水位传感器端口: GPIOA */
#define KY_018_Pin GPIO_PIN_5          /* 左光敏模块(KY-018)引脚: PA5 (DO数字输出) */
#define KY_018_GPIO_Port GPIOA         /* 左光敏模块端口: GPIOA */

/* ============ HC-SR04超声波引脚定义 ============ */
#define Trig_Pin GPIO_PIN_4            /* Trig触发引脚: PA4 */
#define Trig_GPIO_Port GPIOA           /* Trig端口: GPIOA */
#define Echo_Pin GPIO_PIN_0            /* Echo回波引脚: PB0 */
#define Echo_GPIO_Port GPIOB           /* Echo端口: GPIOB */

/* ============ 执行器引脚定义 ============ */
#define BDS300_Pin GPIO_PIN_4          /* 舵机(BDS300)引脚: PB4 (TIM3_CH1) */
#define BDS300_GPIO_Port GPIOB         /* 舵机端口: GPIOB */
#define BUZZER_Pin GPIO_PIN_5          /* 蜂鸣器引脚: PB5 */
#define BUZZER_GPIO_Port GPIOB         /* 蜂鸣器端口: GPIOB */
#define PUMP_Pin GPIO_PIN_3            /* 注水泵(继电器)引脚: PB3 */
#define PUMP_GPIO_Port GPIOB           /* 注水泵端口: GPIOB */
#define AIR_PUMP_Pin GPIO_PIN_10       /* 增氧气泵(继电器)引脚: PB10 */
#define AIR_PUMP_GPIO_Port GPIOB       /* 增氧气泵端口: GPIOB */

/* USER CODE BEGIN Private defines */

/* ============ 按键引脚定义(在main.c中初始化) ============ */
#define MUTE_BUTTON_Pin      GPIO_PIN_6      /* 消音按键引脚: PA6 */
#define MUTE_BUTTON_GPIO_Port GPIOA           /* 消音按键端口: GPIOA */
#define WATER_BUTTON_Pin     GPIO_PIN_15     /* 水位模式按键引脚: PB15 */
#define WATER_BUTTON_GPIO_Port GPIOB          /* 水位模式按键端口: GPIOB */
#define FILL_BUTTON_Pin      GPIO_PIN_2      /* 注水按键引脚: PA2 */
#define FILL_BUTTON_GPIO_Port GPIOA           /* 注水按键端口: GPIOA */
#define AIR_BUTTON_Pin       GPIO_PIN_3      /* 增氧按键引脚: PA3 */
#define AIR_BUTTON_GPIO_Port GPIOA            /* 增氧按键端口: GPIOA */
#define EDIT_BUTTON_Pin      GPIO_PIN_7      /* 编辑模式按键引脚: PC7 */
#define EDIT_BUTTON_GPIO_Port GPIOC           /* 编辑模式按键端口: GPIOC */

/* ============ 报警阈值定义 ============ */
#define TEMP_ALARM_LOW              8.0f      /* 水温过低报警阈值(°C) */
#define TEMP_ALARM_HIGH             30.0f     /* 水温过高报警阈值(°C)，修正为与main.c一致 */
#define PH_SAFE_LOW                 3.0f      /* pH安全下限，修正为与main.c一致 */
#define PH_SAFE_HIGH                13.0f     /* pH安全上限，修正为与main.c一致 */
#define WATER_THRESHOLD             2500      /* Water Sensor接触式水位ADC阈值: >此值=水位过高(水接触传感器) */
#define WATER_SENSOR_HIGH_ADC       2500      /* Water Sensor最高水位ADC阈值: ADC值>此值表示水已到达传感器 */
#define TURBIDITY_THRESHOLD_DEFAULT 80        /* 浊度百分比默认阈值(%) */
#define AIR_PUMP_TEMP_THRESHOLD     28.0f     /* 增氧泵自动启动温度阈值(°C): 高于此值自动增氧 */

/* ============ 舵机PWM脉宽范围 ============ */
#define SERVO_PULSE_MIN   500                 /* 最小脉宽(us): 对应0° */
#define SERVO_PULSE_MID   1500                /* 中间脉宽(us): 对应90° */
#define SERVO_PULSE_MAX   2500                /* 最大脉宽(us): 对应180° */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */