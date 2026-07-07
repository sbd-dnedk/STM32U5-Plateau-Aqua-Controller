/*
 * tim.h - 定时器(TIM)驱动头文件
 *
 * 项目: 鱼塘多传感器监测系统
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 声明TIM3句柄和初始化函数，用于舵机PWM控制
 *       TIM3_CH1 → PB4 → BDS300舵机
 *
 * TIM3 PWM配置:
 *   频率:   50Hz (20ms周期，标准舵机信号)
 *   分辨率: 1us/tick (定时器时钟=1MHz)
 *   脉宽:   500us~2500us 对应 0°~180°
 *   中立:   1500us 对应 90°
 *   PSC:    (SystemCoreClock/1000000)-1 = 159 (160MHz→1MHz)
 *   ARR:    20000-1 = 19999 (20ms周期)
 */
#ifndef __TIM_H__                     /* 防止头文件重复包含 */
#define __TIM_H__

#ifdef __cplusplus                     /* C++环境兼容 */
extern "C" {                           /* 使用C链接方式 */
#endif

#include "main.h"                      /* 主头文件: HAL库、引脚定义 */

extern TIM_HandleTypeDef htim3;        /* TIM3句柄(全局变量，solar_tracker.c中使用) */

void MX_TIM3_Init(void);               /* TIM3初始化函数: 配置50Hz PWM输出 */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim); /* TIM3 MSP后初始化: 配置GPIO复用功能 */

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */