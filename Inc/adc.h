/*
 * adc.h - ADC驱动头文件
 *
 * 项目: 鱼塘多传感器监测系统
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 声明ADC1句柄和初始化函数，用于传感器数据采集
 *       ADC1用于采集pH值、浊度、水位三个模拟信号
 *
 * ADC1配置:
 *   分辨率:  12位 (0~4095)
 *   模式:    单次转换 (主循环中每次手动触发)
 *   扫描:    禁用 (单通道，每次动态切换通道)
 *   时钟源:  HSI (高速内部振荡器)
 *   采样时间: 5个ADC时钟周期 (快速采样)
 *   触发:    软件触发
 *
 * 传感器通道:
 *   PC0 → ADC1_IN1 → pH值 (PH-4502C)
 *   PC2 → ADC1_IN3 → 浊度 (TS-300B)
 *   PA1 → ADC1_IN6 → 水位 (水位传感器)
 */
#ifndef __ADC_H__                     /* 防止头文件重复包含 */
#define __ADC_H__

#ifdef __cplusplus                     /* C++环境兼容 */
extern "C" {                           /* 使用C链接方式 */
#endif

#include "main.h"                      /* 主头文件: HAL库、引脚定义 */

extern ADC_HandleTypeDef hadc1;        /* ADC1句柄(全局变量，main.c中使用) */

void MX_ADC1_Init(void);               /* ADC1初始化函数: 配置12位分辨率，单次转换模式 */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */