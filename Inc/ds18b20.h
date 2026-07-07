/*
 * ds18b20.h - DS18B20 数字温度传感器驱动头文件 (1-Wire单总线协议)
 *
 * 硬件: DS18B20接在PA0，通过1-Wire协议通信
 * 测量范围: -55°C ~ +125°C，精度 ±0.5°C
 * 分辨率: 12位 (0.0625°C/LSB)
 *
 * 接口:
 *   DS18B20_Init()           - 初始化GPIO和DWT，复位传感器
 *   DS18B20_ReadTemperature() - 阻塞式温度读取(旧版，约750ms)
 *   DS18B20_StartConversion() - 非阻塞式: 启动温度转换
 *   DS18B20_IsConversionDone()- 非阻塞式: 检查转换是否完成
 *   DS18B20_ReadResult()      - 非阻塞式: 读取转换结果
 */
#ifndef DS18B20_H
#define DS18B20_H

#include "stm32u5xx_hal.h"

#define DS18B20_GPIO_PORT GPIOA          /* DS18B20数据引脚所在端口 */
#define DS18B20_GPIO_PIN  GPIO_PIN_0     /* DS18B20数据引脚: PA0 */

void  DS18B20_DelayUs(uint32_t us);      /* 微秒级延时(基于DWT) */
void  DS18B20_Init(void);                 /* 初始化DS18B20: GPIO配置+复位 */
float DS18B20_ReadTemperature(void);      /* 阻塞式温度读取(旧版, 约750ms) */

/* 非阻塞式API: 分离转换和读取，避免阻塞主循环 */
void    DS18B20_StartConversion(void);    /* 启动温度转换(非阻塞) */
uint8_t DS18B20_IsConversionDone(void);   /* 检查转换是否完成(非阻塞) */
float   DS18B20_ReadResult(void);         /* 读取转换结果(非阻塞) */

#endif