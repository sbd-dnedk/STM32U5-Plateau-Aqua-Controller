/*
 * keypad.h - 3x4矩阵键盘扫描驱动头文件
 *
 * 按键布局 (4行 x 3列):
 *   [1] [2] [3]
 *   [4] [5] [6]
 *   [7] [8] [9]
 *   [#] [0] [*]
 *
 * 引脚分配:
 *   行1=PC6,  行2=PC8,  行3=PC9,  行4=PC10  (推挽输出, 扫描时依次拉低)
 *   列1=PC11, 列2=PC12, 列3=PC1   (输入上拉, 无备份域引脚问题)
 *
 * 扫描原理: 依次将每行拉低, 读列电平, 低电平即对应按键按下
 *   第3列使用PC1而非PC13, 避免备份域引脚问题
 */

#ifndef __KEYPAD_H
#define __KEYPAD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32u5xx_hal.h"

/* ============ 矩阵键盘引脚定义 ============ */
#define KEYPAD_ROW1_Pin       GPIO_PIN_6
#define KEYPAD_ROW1_GPIO_Port GPIOC
#define KEYPAD_ROW2_Pin       GPIO_PIN_8
#define KEYPAD_ROW2_GPIO_Port GPIOC
#define KEYPAD_ROW3_Pin       GPIO_PIN_9
#define KEYPAD_ROW3_GPIO_Port GPIOC
#define KEYPAD_ROW4_Pin       GPIO_PIN_10
#define KEYPAD_ROW4_GPIO_Port GPIOC

#define KEYPAD_COL1_Pin       GPIO_PIN_11
#define KEYPAD_COL1_GPIO_Port GPIOC
#define KEYPAD_COL2_Pin       GPIO_PIN_12
#define KEYPAD_COL2_GPIO_Port GPIOC
#define KEYPAD_COL3_Pin       GPIO_PIN_1
#define KEYPAD_COL3_GPIO_Port GPIOC

/* ============ 按键返回值定义 ============ */
#define KEYPAD_NONE  0xFF   /* 无按键按下 */
#define KEYPAD_HASH  0xFE   /* '#'键(移位) */
#define KEYPAD_STAR  0xFD   /* '*'键(确认) */

/* ============ 函数声明 ============ */

/*
 * Keypad_Scan - 扫描矩阵键盘, 返回按下的键值
 * 返回: 0x00~0x09 = 数字键0~9
 *       KEYPAD_HASH(0xFE) = '#'
 *       KEYPAD_STAR(0xFD) = '*'
 *       KEYPAD_NONE(0xFF) = 无按键
 * 注意: 调用间隔建议≥10ms以消抖
 *        GPIO初始化在gpio.c的MX_GPIO_Init中完成, 无需额外调用Keypad_Init
 */
uint8_t Keypad_Scan(void);
void     Keypad_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __KEYPAD_H */