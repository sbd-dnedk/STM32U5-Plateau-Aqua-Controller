/*
 * rtc.h - RTC实时时钟驱动头文件
 *
 * 项目: 鱼塘多传感器监测系统
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 声明RTC句柄和初始化函数，为系统提供日期时间
 *       用于OLED显示时间、夜间模式判断(追光模块)
 *
 * RTC配置:
 *   时钟源: LSI (低速内部振荡器, 约32KHz)
 *   格式:   BCD格式 (时分秒用十六进制表示)
 *   时间制: 24小时制
 *   预分频: 异步127 + 同步255
 *   默认时间: 2026-06-01 15:30:00
 */
#ifndef __RTC_H__                     /* 防止头文件重复包含 */
#define __RTC_H__

#ifdef __cplusplus                     /* C++环境兼容 */
extern "C" {                           /* 使用C链接方式 */
#endif

#include "main.h"                      /* 主头文件: HAL库、引脚定义 */

extern RTC_HandleTypeDef hrtc;         /* RTC句柄(全局变量，main.c和solar_tracker.c中使用) */

void MX_RTC_Init(void);                /* RTC初始化函数: 配置时钟源、设置默认时间 */

#ifdef __cplusplus
}
#endif

#endif /* __RTC_H__ */