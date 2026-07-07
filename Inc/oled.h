/*
 * oled.h - SSD1306 OLED显示屏驱动头文件（128×64像素，I2C通信）
 *
 *  Created on: 2026年5月11日
 *      Author: 张雄
 *
 *  应用项目：TS-300 OLED 液体浊度检测系统
 *  硬件：0.96寸OLED模块，SSD1306控制器，I2C接口
 *        SCL → PB6, SDA → PB7（NUCLEO-U545RE-Q）
 *        I2C 7位地址 = 0x3C（对应8位写地址 = 0x78）
 *  显示模式：页寻址模式（8页×128列），垂直方向字节映射（LSB对应页顶部像素）
 *  支持字体：8×16 ASCII（96字符）+ 16×16 宋体汉字（29字）
 *  字模来源：ASCII=PCtoLCD2002, 汉字=Python PIL simsun.ttc 16px渲染
 *  汉字格式：[col0_U,col0_L, col1_U,col1_L, ..., col15_U,col15_L] 逐列式逆向下高位
 */

#ifndef OLED_H                            // 防止头文件重复包含
#define OLED_H

#include "stm32u5xx_hal.h"              // STM32U5 HAL库，提供HAL_StatusTypeDef和uint8_t等类型

// OLED I2C地址（7位地址0x3C左移1位=0x78，STM32U5 HAL库I2C API使用8位写地址）
#define OLED_I2C_ADDR 0x78               // SSD1306 I2C从机地址（8位写地址格式）

// ============ 汉字字模索引枚举（16×16点阵，每字占32字节） ============
// 枚举值与oled.c中OLED_ChineseFont数组的排列顺序严格一一对应，不可调换
// 字模来源：Python PIL simsun.ttc 16px → 逐列式逆向下高位格式
enum {
  CHN_温 = 0,   // 温 — 温度（扩展用）
  CHN_度,       // 度 — 温度/浊度通用单位
  CHN_水,       // 水 — 液体/水位
  CHN_检,       // 检 — 检测
  CHN_测,       // 测 — 检测
  CHN_当,       // 当 — 当前值
  CHN_前,       // 前 — 当前值
  CHN_正,       // 正 — 正常状态
  CHN_常,       // 常 — 正常/异常
  CHN_报,       // 报 — 报警/报告
  CHN_警,       // 警 — 报警提示
  CHN_高,       // 高 — 高于阈值
  CHN_低,       // 低 — 低于阈值
  CHN_限,       // 限 — 上限/下限
  CHN_上,       // 上 — 上限
  CHN_下,       // 下 — 下限
  CHN_来,       // 来 — 未来
  CHN_摄,       // 摄 — 摄氏度
  CHN_氏,       // 氏 — 摄氏度
  CHN_满,       // 满 — 水满溢出（扩展用）
  CHN_溢,       // 溢 — 溢出报警（扩展用）
  CHN_位,       // 位 — 水位（扩展用）
  CHN_告,       // 告 — 警告提示
  CHN_超,       // 超 — 超过阈值
  CHN_过,       // 过 — 超过
  CHN_阙,       // 阙 — 报警阈值（阙值即用户可调的浊度报警门限）
  CHN_值,       // 值 — 数值/阈值数值
  CHN_浊,       // 浊 — 浊度（TS-300B+调理板采集的液体浑浊程度百分比）
  CHN_异,       // 异 — 异常状态（浊度超阈值时显示"浊度异常"）
  CHN_COUNT     // 汉字总数（共29字），用于OLED_ShowChinese中的越界检查
};

// ============ 公开接口函数声明 ============

// 函数：OLED_Init
// 功能：上电等待100ms→I2C设备检测→发送SSD1306初始化序列（时钟、多路复用、电荷泵、
//       对比度、寻址模式等）→清屏全黑
// 返回：HAL_OK=I2C通信正常初始化成功，HAL_ERROR=OLED未接线或I2C地址错误
HAL_StatusTypeDef OLED_Init(void);

// 函数：OLED_Clear
// 功能：清空全屏，遍历8页×128列全部写入0x00使所有像素变黑
// 使用：OLED_Init中自动调用一次，也可手动调用全屏刷新
void OLED_Clear(void);

// 函数：OLED_ShowString
// 功能：在指定页列坐标显示ASCII字符串（8×16像素字体，含空格~DEL共96字符）
// 参数：x=起始列地址(0~127)，y=起始页地址(0~6)，str=以\0结尾的C字符串
// 注意：每字符占8列（水平）×2页（垂直）=16像素高，超出128列不截断不换行
void OLED_ShowString(uint8_t x, uint8_t y, const char *str);

// 函数：OLED_ShowChinese
// 功能：在指定位置显示16×16宋体汉字（逐列式扫描，16列×2页）
// 参数：x=起始列地址(0~111)，y=起始页地址(0~5)，index=汉字索引(CHN_*枚举值)
// 注意：每汉字占16列×2页，index≥CHN_COUNT时自动忽略不显示
void OLED_ShowChinese(uint8_t x, uint8_t y, uint8_t index);

// 函数：OLED_ShowFloat
// 功能：显示浮点数（手动拆分整数+小数部分，不依赖printf的%f格式化）
// 参数：x=起始列(0~127)，y=起始页(0~6)，num=浮点数值，decimals=小数位数
// 原理：nano.specs精简了浮点printf支持（%f不可用），故用整数运算+snprintf替代
//       例：OLED_ShowFloat(40,4,85.3,1) → 显示"85.3"
// 注意：末尾自动补2空格，帮助覆盖旧内容的残留像素
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t decimals);

// 函数：OLED_ShowFloatW
// 功能：显示固定宽度浮点数（补空格至width字符宽，彻底消除值变更时的残影）
// 参数：x=起始列，y=起始页，num=浮点值，decimals=小数位数，width=固定字符宽度
//       例：OLED_ShowFloatW(40,4,5.0,1,5) → "5.0  "（固定5字符=40像素，覆盖旧内容）
void OLED_ShowFloatW(uint8_t x, uint8_t y, float num, uint8_t decimals, uint8_t width);

// ============ OLED刷新时间预算控制 (用于main.c中设置超时起点) ============
// 设置 oled_timeout_tick = HAL_GetTick(), oled_timeout_enabled = 1 后再调用刷新函数
// 刷新完成后将 oled_timeout_enabled = 0 恢复
// 刷新过程中若耗时超过100ms, WriteCmd/WriteData 会返回0, 触发上层函数提前中止
extern volatile uint32_t oled_timeout_tick;    /* 刷新开始时间戳(ms) */
extern volatile uint8_t  oled_timeout_enabled;  /* 超时控制使能: 1=启用, 0=禁用 */

#endif/* INC_OLED_H_ */                   // 条件编译结束
