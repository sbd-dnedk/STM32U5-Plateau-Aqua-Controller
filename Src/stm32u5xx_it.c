/*
 * stm32u5xx_it.c - 中断服务函数实现
 *
 * 项目: 鱼塘多传感器监测系统
 * 硬件: NUCLEO-U545RE-Q (STM32U545RET6Q)
 * 功能: 实现所有Cortex-M33异常处理函数和STM32外设中断处理函数
 *       中断向量表位于 startup_stm32u5xx.s 汇编文件，发生中断时自动跳转到此文件对应函数
 *
 * 异常处理策略:
 *   NMI/HardFault/MemManage/BusFault/UsageFault: 进入死循环(等待调试器或看门狗复位)
 *   SVC/DebugMon/PendSV: 空函数(本项目不使用RTOS)
 *   SysTick: 调用HAL_IncTick()递增系统滴答计数器(1ms时基)
 *   EXTI0: 外部中断线0(PB0 Echo回波引脚)，HC-SR04超声波测距时序捕获
 *   EXTI13: 外部中断线13(PB13按键)，未使用(按键在main.c中轮询)
 */
#include "main.h"                    /* 主头文件: HAL库、引脚定义 */
#include "hcsr04.h"                  /* HC-SR04超声波测距: echo_start/echo_end/echo_done变量 */
#include "stm32u5xx_it.h"            /* 中断函数声明头文件 */

/******************************************************************************/
/*           Cortex-M33 处理器异常处理函数                                    */
/******************************************************************************/

/*
 * NMI_Handler: 不可屏蔽中断处理
 * 触发条件: 发生了不可屏蔽的硬件错误(如时钟安全系统故障)
 * 处理方式: 进入死循环，等待调试器或看门狗复位
 */
void NMI_Handler(void)
{
  while (1)                           /* 死循环: 等待看门狗复位 */
  {
  }
}

/*
 * HardFault_Handler: 硬件错误中断处理
 * 触发条件: 非法内存访问、总线错误升级、或其他不可恢复的硬件异常
 * 处理方式: 进入死循环，调试时可设置断点在此处分析故障原因
 */
void HardFault_Handler(void)
{
  while (1)                           /* 死循环: 等待看门狗复位或调试器介入 */
  {
  }
}

/*
 * MemManage_Handler: 内存管理错误中断处理
 * 触发条件: MPU(内存保护单元)违规访问，如访问受保护的区域
 * 处理方式: 进入死循环
 */
void MemManage_Handler(void)
{
  while (1)                           /* 死循环: 等待看门狗复位 */
  {
  }
}

/*
 * BusFault_Handler: 总线错误中断处理
 * 触发条件: 取指令错误、数据访问错误(如访问不存在的外设地址)
 * 处理方式: 进入死循环
 */
void BusFault_Handler(void)
{
  while (1)                           /* 死循环: 等待看门狗复位 */
  {
  }
}

/*
 * UsageFault_Handler: 用法错误中断处理
 * 触发条件: 未定义指令、协处理器错误、除零、对齐错误等
 * 处理方式: 进入死循环
 */
void UsageFault_Handler(void)
{
  while (1)                           /* 死循环: 等待看门狗复位 */
  {
  }
}

/*
 * SVC_Handler: 系统服务调用中断处理
 * 触发条件: 执行SVC汇编指令(Supervisor Call)
 * 本项目不使用RTOS，此函数为空实现
 */
void SVC_Handler(void)
{
}

/*
 * DebugMon_Handler: 调试监视器中断处理
 * 触发条件: 调试器事件
 * 本项目不使用，此函数为空实现
 */
void DebugMon_Handler(void)
{
}

/*
 * PendSV_Handler: 可挂起系统调用中断处理
 * 触发条件: 可挂起的系统服务请求
 * 典型用途: RTOS任务上下文切换(本项目不使用RTOS)
 */
void PendSV_Handler(void)
{
}

/*
 * SysTick_Handler: 系统滴答定时器中断处理
 * 触发频率: 每1ms触发一次(HAL库默认配置)
 * 功能: 调用HAL_IncTick()递增系统滴答计数器
 *       所有依赖HAL_GetTick()的延时和超时都基于此中断
 */
void SysTick_Handler(void)
{
  HAL_IncTick();                      /* 递增HAL库系统滴答计数器(每次+1ms) */
}

/******************************************************************************/
/* STM32U5xx 外设中断处理函数                                                  */
/* 在此处添加使用的外设中断处理函数                                              */
/******************************************************************************/

/*
 * EXTI0_IRQHandler: 外部中断线0 中断处理 - HC-SR04 Echo回波信号
 * 对应引脚: PB0 (HC-SR04超声波Echo回波输入)
 * 工作流程:
 *   上升沿(回波开始) → 记录echo_start时间戳(DWT->CYCCNT) → 切换为下降沿触发
 *   下降沿(回波结束) → 记录echo_end时间戳 → 设置echo_done=1 → 切换回上升沿
 * 优化: 直接操作EXTI寄存器切换边沿(比HAL_GPIO_Init快100倍以上)
 */
void EXTI0_IRQHandler(void)
{
  if (__HAL_GPIO_EXTI_GET_IT(ECHO_PIN) != 0x00u)        /* 检查EXTI0中断标志 */
  {
    __HAL_GPIO_EXTI_CLEAR_IT(ECHO_PIN);                  /* 清除中断标志 */
    echo_isr_cnt++;                                      /* 诊断计数器: 每次ISR触发+1 */

    if (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_SET)  /* 上升沿: Echo变高, 回波开始 */
    {
      echo_start = DWT->CYCCNT;                          /* 记录上升沿DWT时间戳 */
      echo_rising = 1;                                   /* 通知主循环: 上升沿已捕获, 需轮询下降沿 */
      /* 切换为下降沿触发: 关闭上升沿 → 使能下降沿(作为备用, 轮询为主) */
      EXTI->RTSR1 &= ~EXTI_RTSR1_RT0;                    /* 禁止EXTI0上升沿触发 */
      EXTI->FTSR1 |= EXTI_FTSR1_FT0;                     /* 使能EXTI0下降沿触发 */
    }
    else                                                   /* 下降沿: Echo变低, 回波结束 */
    {
      echo_end = DWT->CYCCNT;                            /* 记录下降沿DWT时间戳 */
      echo_done = 1;                                     /* 设置测量完成标志 */
      echo_falling_cnt++;                                /* 诊断计数器: 下降沿+1 */
      /* 切换回上升沿触发: 关闭下降沿 → 使能上升沿(准备下次测量) */
      EXTI->FTSR1 &= ~EXTI_FTSR1_FT0;                    /* 禁止EXTI0下降沿触发 */
      EXTI->RTSR1 |= EXTI_RTSR1_RT0;                     /* 使能EXTI0上升沿触发 */
    }
  }
}

/*
 * EXTI13_IRQHandler: 外部中断线13 中断处理
 * 对应引脚: PB13 (浊度显示模式按键)
 * 注意: 本项目按键使用轮询方式(main.c中)，此中断未使用
 */
void EXTI13_IRQHandler(void)
{
  /* 按键使用轮询方式，此中断保留为空 */
}