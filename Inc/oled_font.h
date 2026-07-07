/*
 * oled_font.h - OLED字模库头文件（8×16 ASCII + 16×16 宋体汉字）
 *
 *  Created on: 2026年5月11日
 *      Author: 张雄
 *
 *  应用项目：TS-300 OLED 液体浊度检测系统
 *  功能：声明8×16 ASCII字模库（96字符，空格~删除符）
 *        和16×16宋体汉字字模库（29字，simsun.ttc统一渲染）
 *  字模数据定义：ASCII在oled.c的OLED_F8x16[96][16]中
 *               汉字在oled.c的OLED_ChineseFont[CHN_COUNT][32]中
 *  存储格式：
 *    ASCII每字16字节（前8字节=上半8行 + 后8字节=下半8行，逐行式存储）
 *    汉字每字32字节（col0_U, col0_L, col1_U, col1_L ... col15_U, col15_L，逐列式逆向下高位）
 *    汉字索引对应oled.h中CHN_*枚举值（CHN_温=0, CHN_度=1, ..., CHN_浊=27, CHN_异=28）
 */

#ifndef __OLED_FONT_H                    // 防止头文件重复包含
#define __OLED_FONT_H

#include "stm32u5xx_hal.h"              // STM32U5 HAL库，提供uint8_t等类型定义

// 8×16 ASCII字模数组：96个可打印字符，索引=ASCII码值-空格(0x20)
// 每字符占16字节：前8字节=上半8行像素，后8字节=下半8行像素，逐行式存储
// 用于OLED_ShowString在OLED上显示英文、数字和符号
extern const uint8_t OLED_F8x16[][16];

// 16×16 汉字字模数组：每字占32字节（16列×2字节/列），逐列式+逆向下高位存储
// 索引严格对应oled.h中CHN_*枚举值，顺序不得调换
// 格式：[col0_U, col0_L, col1_U, col1_L, ..., col15_U, col15_L]
//   col_U = 该列上半8行像素(写入Page y)
//   col_L = 该列下半8行像素(写入Page y+1)
//   LSB = 页顶部像素
// PCtoLCD2002等价设置：宋体16×16 逐列式 阴码 逆向(低位在前) 列行式 C51格式
// 实际来源：Python PIL simsun.ttc 16px渲染（浊、异二字）
extern const uint8_t OLED_ChineseFont[][32];

#endif                                   // __OLED_FONT_H 条件编译结束
