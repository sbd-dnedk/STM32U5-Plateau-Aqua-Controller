/*
 * gpio.h - GPIO驱动头文件
 *
 * 项目: 鱼塘多传感器监测系统
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 声明GPIO初始化函数，配置所有引脚的工作模式
 *       由CubeMX生成，在main.c的MX_GPIO_Init()中调用
 *
 * 引脚功能分配:
 *   模拟输入: PC0(pH), PC2(浊度), PA1(水位)
 *   数字输入: PA5(左光敏DO), PC3(右光敏DO), PA6(消音), PB8/PB13/PB14(模式按键)
 *   复用功能: PB4(TIM3_CH1舵机), PB5(蜂鸣器), PB6/PB7(I2C1)
 *   输出:     PA4(HC-SR04 Trig)
 */
#ifndef __GPIO_H__                    /* 防止头文件重复包含 */
#define __GPIO_H__

#ifdef __cplusplus                     /* C++环境兼容 */
extern "C" {                           /* 使用C链接方式 */
#endif

#include "main.h"                      /* 主头文件: HAL库、引脚定义 */

void MX_GPIO_Init(void);               /* GPIO初始化函数: 配置所有引脚的工作模式 */

#ifdef __cplusplus
}
#endif

#endif /* __GPIO_H__ */