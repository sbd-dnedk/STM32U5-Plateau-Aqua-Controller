/*
 * buzzer.h - MH-FMD 有源蜂鸣器驱动头文件
 *
 * 硬件: MH-FMD有源蜂鸣器模块接在PB5
 * 驱动方式: 开漏输出(Open-Drain)
 *   PB5=低电平 → 蜂鸣器响
 *   PB5=浮空(BSRR置位) → 蜂鸣器静音
 *
 * 报警逻辑(在main.c中):
 *   任一传感器报警 → 未消音时蜂鸣器响
 *   按PA6消音键 → 当前报警周期内静音
 *   所有报警解除 → 自动重置消音状态
 */
#ifndef BUZZER_H
#define BUZZER_H

#include "stm32u5xx_hal.h"

#define BUZZER_GPIO_PORT GPIOB            /* 蜂鸣器引脚所在端口 */
#define BUZZER_GPIO_PIN  GPIO_PIN_5       /* 蜂鸣器引脚: PB5 */

void Buzzer_Init(void);       /* 初始化蜂鸣器: GPIO开漏输出配置 */
void Buzzer_On(void);         /* 蜂鸣器响: PB5拉低 */
void Buzzer_Off(void);        /* 蜂鸣器静音: PB5浮空(开漏输出置位) */
void Buzzer_Toggle(void);     /* 蜂鸣器翻转: 切换响/静音状态 */

#endif