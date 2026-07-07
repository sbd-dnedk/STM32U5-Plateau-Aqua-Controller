/*
 * buzzer.c - MH-FMD 有源蜂鸣器驱动实现
 *
 * 硬件: MH-FMD有源蜂鸣器模块接在PB5
 * 驱动方式: 开漏输出(Open-Drain)
 *   PB5=低电平(OD输出驱动拉低) → 有源蜂鸣器上电发声
 *   PB5=浮空(OD输出置位=关断NMOS) → 蜂鸣器断电静音
 *
 * 为什么用开漏而非推挽:
 *   MH-FMD模块为5V供电，STM32U5为3.3V IO
 *   开漏输出+外部上拉可兼容不同电压电平
 */
#include "buzzer.h"

/* 初始化蜂鸣器: 配置PB5为开漏输出，默认静音 */
void Buzzer_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};       /* GPIO初始化结构体 */
  __HAL_RCC_GPIOB_CLK_ENABLE();                 /* 使能GPIOB时钟 */
  GPIO_InitStruct.Pin   = BUZZER_GPIO_PIN;      /* 引脚: PB5 */
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;  /* 开漏输出模式(兼容5V模块) */
  GPIO_InitStruct.Pull  = GPIO_NOPULL;          /* 无内部上下拉(依赖外部上拉) */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;  /* 低速(蜂鸣器无需高速切换) */
  HAL_GPIO_Init(BUZZER_GPIO_PORT, &GPIO_InitStruct);  /* 应用GPIO配置 */
  BUZZER_GPIO_PORT->BSRR = BUZZER_GPIO_PIN;     /* 置位→浮空→默认静音 */
}

/* 蜂鸣器响: 开漏输出拉低PB5 */
void Buzzer_On(void)
{
  BUZZER_GPIO_PORT->BRR = BUZZER_GPIO_PIN;      /* BRR复位→输出低电平→蜂鸣器响 */
}

/* 蜂鸣器静音: 开漏输出置位PB5(浮空) */
void Buzzer_Off(void)
{
  BUZZER_GPIO_PORT->BSRR = BUZZER_GPIO_PIN;     /* BSRR置位→输出浮空→蜂鸣器静音 */
}

/* 蜂鸣器状态翻转(调试用) */
void Buzzer_Toggle(void)
{
  HAL_GPIO_TogglePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);  /* 翻转PB5输出电平 */
}