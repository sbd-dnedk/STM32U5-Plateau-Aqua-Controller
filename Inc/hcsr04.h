/*
 * hcsr04.h - HC-SR04 超声波测距模块驱动头文件
 *
 * 硬件: HC-SR04接在 PA4(Trig) + PB0(Echo)
 * 引脚: Trig=PA4(推挽输出), Echo=PB0(外部中断输入, EXTI0)
 *
 * 工作原理:
 *   1. Trig发送≥10μs高电平脉冲
 *   2. 模块自动发送8个40kHz超声波脉冲
 *   3. Echo引脚输出高电平，持续时间 = 超声波往返时间
 *   4. 距离 = 高电平时间(μs) × 声速 / 20000 (声速 = 331.3 + 0.606×T, 温度补偿)
 *
 * 时序实现: 使用DWT周期计数器(32位, 频率=SystemCoreClock, 自适应时钟)
 *   Echo上升沿中断(EXTI0) → 记录echo_start → 切换为下降沿触发
 *   Echo下降沿中断(EXTI0) → 记录echo_end → 设置echo_done → 切换回上升沿
 *
 * 水位计算: water_level = CONTAINER_HEIGHT_M + SENSOR_OFFSET_M - distance_m
 *   例: 容器高0.8m, 偏移0m, 测得距离0.3m → 水位 = 0.8 - 0.3 = 0.5m
 */
#ifndef HCSR04_H
#define HCSR04_H

#include "stm32u5xx_hal.h"

/* ============ HC-SR04 引脚定义 ============ */
#define TRIG_PIN           GPIO_PIN_4      /* Trig触发引脚: PA4 */
#define TRIG_PORT          GPIOA            /* Trig端口: GPIOA */
#define ECHO_PIN           GPIO_PIN_0      /* Echo回波引脚: PB0 */
#define ECHO_PORT          GPIOB            /* Echo回波端口: GPIOB */

/* ============ HC-SR04 参数定义 ============ */
#define ECHO_TIMEOUT_MS      30            /* Echo超时时间(ms): 超声波往返5m约需30ms */
#define DIST_MIN_CM          2.0f          /* 最小有效距离(cm): HC-SR04盲区2cm */
#define DIST_MAX_CM          400.0f        /* 最大有效距离(cm): HC-SR04最大量程4m */
#define SAMPLE_COUNT         5             /* 中值滤波采样数: 5次测距取中值, 提高抗干扰能力 */
#define OUTLIER_THRESHOLD    0.30f         /* 异常值剔除阈值: 新值与滤波值偏差>30%则丢弃 */

/* 温度补偿: 声速 v = 331.3 + 0.606 × T(m/s), T为摄氏温度 */
#define SPEED_OF_SOUND_BASE  331.3f        /* 0°C时声速基准(m/s) */
#define SPEED_OF_SOUND_COEFF 0.606f        /* 声速温度系数(m/s/°C) */

/* ============ 鱼塘容器参数 ============ */
#define DEFAULT_CONTAINER_HEIGHT_CM  8.5f   /* 默认容器高度(厘米), 小水杠0~8.5cm量程 */
#define SENSOR_OFFSET_M      0.114f         /* 传感器安装偏移(米): 传感器高于容器顶部11.4cm, 距容器底部19.4cm */
#define WATER_LEVEL_LOW_CM   2.0f           /* 水位过低报警阈值(厘米), 低于2cm报警 */
#define WATER_LEVEL_HIGH_CM  8.0f           /* 水位过高报警阈值(厘米), 高于8cm报警 */

/* ============ 可校准全局变量(供main.c和edit_param.c修改) ============ */
extern float container_height_cm;          /* 容器高度(厘米), 默认8.5, 小水杠量程, 可通过键盘修改校准 */
extern float raw_distance_cm;              /* 最近一次有效原始距离(厘米), 用于调试显示 */
extern float raw_distance_diag;            /* 最近一次原始距离(厘米, 含无效值), 用于诊断 */

/* ============ 全局变量(由中断服务函数设置) ============ */
extern volatile uint32_t echo_start;        /* Echo上升沿时间戳(DWT->CYCCNT), 在中断中设置 */
extern volatile uint32_t echo_end;          /* Echo下降沿时间戳(DWT->CYCCNT), 在中断中设置 */
extern volatile uint8_t  echo_done;         /* Echo测量完成标志: 0=等待中, 1=可读取 */
extern volatile uint8_t  echo_rising;       /* 上升沿已捕获标志: 0=等待上升沿, 1=上升沿已捕获, 需轮询下降沿 */
extern volatile uint32_t echo_isr_cnt;      /* 诊断计数器: EXTI0 ISR触发总次数(调试用) */
extern volatile uint32_t echo_trig_cnt;     /* 诊断计数器: 触发脉冲发送次数(调试用) */
extern volatile uint32_t echo_ready_cnt;    /* 诊断计数器: 数据就绪次数(调试用) */
extern volatile uint32_t echo_falling_cnt;  /* 诊断计数器: 下降沿次数(ISR+轮询, 调试用) */

/* ============ 函数声明 ============ */
void  HCSR04_Init(void);                    /* 初始化HC-SR04: 使能DWT周期计数器 */
void  HCSR04_ReinitEXTI(void);              /* 重新配置EXTI0(不重置DWT): 供DS18B20重初始化后恢复Echo中断 */
void  HCSR04_Trigger(void);                 /* 发送10μs触发脉冲，启动一次测距 */
float HCSR04_GetDistanceCM(float temp_c);   /* 获取距离(cm)，temp_c为当前水温(°C)用于声速补偿, -1=无效数据 */
float HCSR04_GetWaterLevelM(float temp_c);  /* 获取水位(m)，temp_c为当前水温(°C)用于声速补偿, 基于容器高度换算 */
float HCSR04_GetWaterLevelCM(float temp_c); /* 获取水位(cm)，temp_c为当前水温(°C)用于声速补偿, 小水杠容器高度换算 */
int   HCSR04_IsDataReady(void);             /* 检查是否有新的测距数据可读(1=就绪, 0=等待) */
float HCSR04_MeasureBlocking(float temp_c); /* 全轮询阻塞式单次测距(cm), 不依赖中断, 不受BASEPRI影响, 触发+轮询两沿一气呵成 */

#endif