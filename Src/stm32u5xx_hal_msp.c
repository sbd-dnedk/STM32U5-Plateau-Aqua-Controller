/*
 * stm32u5xx_hal_msp.c - HAL MSP (MCU Support Package) 初始化实现
 *
 * 项目: 鱼塘多传感器监测系统
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 实现HAL库的MSP初始化函数
 *       MSP = MCU Support Package，负责底层硬件初始化(时钟、电源等)
 *       HAL_MspInit() 在 HAL_Init() 内部被调用
 *
 * 注意: 各外设的MSP初始化(如ADC1/I2C1/RTC的MspInit)在各自的驱动文件中实现
 *       本文件仅包含全局MSP初始化
 */
#include "main.h"                    /* 主头文件: HAL库、引脚定义 */

/*
 * HAL_MspInit: 全局MSP初始化
 * 调用时机: HAL_Init() 内部自动调用
 * 功能: 使能PWR时钟、使能VddA模拟电源
 */
void HAL_MspInit(void)
{
  __HAL_RCC_PWR_CLK_ENABLE();       /* 使能PWR(电源控制)外设时钟: 后续配置电压调节器需要 */
  HAL_PWREx_EnableVddA();           /* 使能VddA模拟电源域: 为ADC/DAC/比较器等模拟外设供电 */
}