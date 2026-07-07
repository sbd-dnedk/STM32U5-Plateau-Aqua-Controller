/*
 * i2c.h - I2C驱动头文件
 *
 * 项目: 鱼塘多传感器监测系统
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 声明I2C1句柄和初始化函数，用于OLED通信
 *       I2C1: SCL=PB6, SDA=PB7 (复用功能AF4)
 *
 * I2C配置:
 *   模式:   主机模式 (Master)
 *   速度:   400KHz Fast Mode
 *   寻址:   7位地址
 *   从机:   SSD1306 OLED (0x3C << 1 = 0x78)
 *   滤波:   模拟滤波开启 + 数字滤波0
 */
#ifndef __I2C_H__                     /* 防止头文件重复包含 */
#define __I2C_H__

#ifdef __cplusplus                     /* C++环境兼容 */
extern "C" {                           /* 使用C链接方式 */
#endif

#include "main.h"                      /* 主头文件: HAL库、引脚定义 */

extern I2C_HandleTypeDef hi2c1;        /* I2C1句柄(全局变量，oled.c中使用) */

void MX_I2C1_Init(void);               /* I2C1初始化函数: 配置400KHz, 开启模拟滤波 */

#ifdef __cplusplus
}
#endif

#endif /* __I2C_H__ */