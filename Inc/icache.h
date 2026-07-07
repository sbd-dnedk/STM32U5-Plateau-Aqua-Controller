/*
 * icache.h - 指令缓存(ICACHE)驱动头文件
 *
 * 项目: 鱼塘多传感器监测系统
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 声明ICACHE初始化函数，加速Flash指令读取
 *       ICACHE是STM32U5系列的指令缓存，可显著提升代码执行速度
 *
 * 配置:
 *   模式: 1路直接映射缓存 (1-way direct mapped)
 *   容量: 8KB
 *   作用: 缓存Flash中的指令，减少Flash访问延迟
 */
#ifndef __ICACHE_H__                  /* 防止头文件重复包含 */
#define __ICACHE_H__

#ifdef __cplusplus                     /* C++环境兼容 */
extern "C" {                           /* 使用C链接方式 */
#endif

#include "main.h"                      /* 主头文件: HAL库、引脚定义 */

void MX_ICACHE_Init(void);             /* ICACHE初始化函数: 配置1路直接映射，使能缓存 */

#ifdef __cplusplus
}
#endif

#endif /* __ICACHE_H__ */