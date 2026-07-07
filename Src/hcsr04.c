/*
 * hcsr04.c - HC-SR04 超声波测距模块驱动实现
 *
 * 硬件: HC-SR04接在 PA4(Trig) + PB0(Echo)
 * 引脚: Trig=PA4(推挽输出), Echo=PB0(外部中断输入, EXTI0)
 *
 * 工作原理:
 *   1. Trig发送≥10μs高电平脉冲
 *   2. 模块自动发送8个40kHz超声波脉冲
 *   3. Echo引脚输出高电平，持续时间 = 超声波往返时间
 *   4. 距离 = 高电平时间(μs) × 声速 / 2
 *
 * 时序实现: 使用DWT周期计数器(32位, 频率=SystemCoreClock自适应)
 *   Echo上升沿中断(EXTI0) → 记录echo_start → 切换为下降沿触发
 *   Echo下降沿中断(EXTI0) → 记录echo_end → 设置echo_done → 切换回上升沿
 *
 * 距离计算(动态公式 + 温度补偿):
 *   time_us = ticks / (SystemCoreClock / 1000000)
 *   声速 v = 331.3 + 0.606 × T(m/s), T为水温(°C)
 *   distance_cm = time_us × v / 20000
 *
 * 精度优化:
 *   - DWT精确延时替代NOP空循环(不受编译器优化影响)
 *   - 5次采样取中值(去掉最大2个和最小2个, 取中间值)
 *   - 异常值剔除: 新值与滤波值偏差>30%则丢弃
 *   - 温度补偿: 根据水温实时修正声速, 高原温差大时尤为关键
 *   - 一阶低通滤波(在main.c中实现, 系数0.3/0.7快速响应, 平滑波动的原始数据)
 *
 * 水位计算:
 *   water_level = CONTAINER_HEIGHT_M + SENSOR_OFFSET_M - distance_cm / 100
 *   例: 容器高0.8m, 传感器偏移0m, 测得距离30cm → 水位 = 0.8 - 0.3 = 0.5m
 */
#include "hcsr04.h"

/* 全局变量: 由EXTI0中断服务函数设置 */
volatile uint32_t echo_start = 0;      /* Echo上升沿时间戳(DWT->CYCCNT) */
volatile uint32_t echo_end   = 0;      /* Echo下降沿时间戳(DWT->CYCCNT) */
volatile uint8_t  echo_done  = 0;      /* 测量完成标志: 1=有新数据, 0=等待中 */
static uint32_t   trigger_tick = 0;    /* 触发脉冲发送时刻的系统滴答(ms) */

/* 诊断计数器: 用于排查水位显示为0的问题 */
volatile uint32_t echo_isr_cnt = 0;    /* EXTI0 ISR触发总次数(上升沿+下降沿, 每次中断+1) */
volatile uint32_t echo_trig_cnt = 0;   /* 触发脉冲发送总次数 */
volatile uint32_t echo_ready_cnt = 0;  /* 数据就绪总次数(含超时) */
volatile uint32_t echo_falling_cnt = 0;/* 下降沿捕获总次数(ISR+轮询) */
volatile uint8_t  echo_rising = 0;     /* 上升沿已捕获标志: 0=等待上升沿, 1=等待下降沿 */

/* 可校准全局变量 */
float container_height_cm = 8.5f;      /* 容器高度(厘米), 默认8.5(小水杠0~8.5cm量程), 可通过键盘校准 */
float raw_distance_cm = 0.0f;          /* 最近一次有效原始距离(厘米), 用于OLED显示调试 */
float raw_distance_diag = 0.0f;        /* 最近一次原始距离(厘米, 含无效值), 用于诊断 */

/* 多采样缓冲区: 用于取中值滤波 */
static float sample_buf[SAMPLE_COUNT]; /* 采样数据缓冲区 */
static uint8_t sample_idx = 0;         /* 当前采样缓冲区索引 */
static uint8_t sample_count = 0;       /* 已采集的有效样本数(0~SAMPLE_COUNT) */

/* delay_us: DWT精确微秒延时(不受编译器优化影响) */
static void delay_us(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;                     /* 记录起始DWT计数值 */
  uint32_t ticks = us * (SystemCoreClock / 1000000); /* 计算目标tick数(自适应SystemCoreClock) */
  while ((DWT->CYCCNT - start) < ticks) {           /* 自旋等待直到达到目标tick数 */
    __NOP();                                         /* 空操作, 防止编译器优化掉循环 */
  }
}

/* HCSR04_Init: 使能DWT周期计数器用于高精度计时，并显式配置EXTI0中断 */
void HCSR04_Init(void)
{
  /* 使能DWT(Data Watchpoint and Trace)模块 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  /* 使能DWT跟踪 */
  DWT->CYCCNT = 0;                                  /* 清零计数器 */
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;              /* 使能周期计数器 */

  /* 显式配置EXTI0: 确保PB0上升沿中断在STM32U5上可靠触发 */
  /* 注意: MX_GPIO_Init已将PB0配置为GPIO_MODE_IT_RISING, 但HAL在某些情况下
   * 可能不会完整配置EXTI寄存器(如被DS18B20的PA0初始化干扰), 此处显式配置确保可靠 */
  EXTI->EXTICR[0] &= ~EXTI_EXTICR1_EXTI0_Msk;       /* 清除EXTI0端口选择 */
  EXTI->EXTICR[0] |= EXTI_EXTICR1_EXTI0_0;           /* EXTI0选择PB0(PB编码=1, 即EXTI0_0位) */
  EXTI->RTSR1 |= EXTI_RTSR1_RT0;                     /* 使能EXTI0上升沿触发 */
  EXTI->FTSR1 &= ~EXTI_FTSR1_FT0;                    /* 禁用EXTI0下降沿触发(初始仅上升沿) */
  EXTI->IMR1 |= EXTI_IMR1_IM0;                       /* 使能EXTI0中断(不屏蔽) */

  /* 使能EXTI0中断(NVIC): PB0 Echo回波信号 */
  HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);           /* 中断优先级: 组2, 子优先级0 */
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);                   /* 使能EXTI0中断 */
}

/* HCSR04_ReinitEXTI: 仅重新配置EXTI0寄存器(PB0上升沿中断), 不重置DWT计数器
 * 用途: 在DS18B20_Init()调用后恢复EXTI0配置, 因为HAL_GPIO_Init(PA0)可能
 *       清除EXTI0的寄存器(PA0和PB0都映射到EXTI0, 但不同端口) */
void HCSR04_ReinitEXTI(void)
{
  EXTI->EXTICR[0] &= ~EXTI_EXTICR1_EXTI0_Msk;       /* 清除EXTI0端口选择 */
  EXTI->EXTICR[0] |= EXTI_EXTICR1_EXTI0_0;           /* EXTI0选择PB0(PB编码=1, 即EXTI0_0位) */
  EXTI->RTSR1 |= EXTI_RTSR1_RT0;                     /* 使能EXTI0上升沿触发 */
  EXTI->FTSR1 &= ~EXTI_FTSR1_FT0;                    /* 禁用EXTI0下降沿触发(初始仅上升沿) */
  EXTI->IMR1 |= EXTI_IMR1_IM0;                       /* 使能EXTI0中断(不屏蔽) */
}

/* HCSR04_Trigger: 发送12μs触发脉冲(DWT精确延时, 不受编译器优化影响) */
void HCSR04_Trigger(void)
{
  echo_done = 0;                                        /* 清除完成标志 */
  echo_rising = 0;                                      /* 清除上升沿标志 */
  trigger_tick = HAL_GetTick();                         /* 记录触发时刻(ms) */
  echo_trig_cnt++;                                      /* 诊断计数器: 触发次数+1 */

  /* 强制重置EXTI0为上升沿触发: 防止上次测量下降沿中断丢失导致EXTI卡在下降沿模式 */
  EXTI->RTSR1 |= EXTI_RTSR1_RT0;                        /* 使能上升沿触发 */
  EXTI->FTSR1 &= ~EXTI_FTSR1_FT0;                       /* 禁用下降沿触发 */
  EXTI->RPR1 |= EXTI_RPR1_RPIF0;                        /* 清除上升沿挂起标志 */
  EXTI->FPR1 |= EXTI_FPR1_FPIF0;                        /* 清除下降沿挂起标志 */

  TRIG_PORT->BRR  = TRIG_PIN;                           /* Trig拉低(确保起始状态) */
  delay_us(5);                                          /* 等待5μs稳定 */
  TRIG_PORT->BSRR = TRIG_PIN;                           /* Trig拉高(开始脉冲) */
  delay_us(12);                                         /* 保持12μs高电平(≥10μs即可) */
  TRIG_PORT->BRR  = TRIG_PIN;                           /* Trig拉低(脉冲结束) */
}

/* HCSR04_IsDataReady: 检查是否有新的测距数据可读
 * 工作流程:
 *   1. echo_done已置位 → 立即返回1(下降沿ISR已捕获, 或轮询已完成)
 *   2. echo_rising已置位 → 上升沿ISR已捕获, 忙等待Echo引脚变低(极短, 回波≤25ms)
 *   3. 超时 → 强制完成(无效数据)
 * 注意: 步骤2忙等待最多25ms, 但HC-SR04每200ms触发一次, 占用时间可接受 */
int HCSR04_IsDataReady(void)
{
  if (echo_done) { echo_ready_cnt++; return 1; }        /* 测量完成，有新数据 */

  /* 上升沿ISR已捕获, 忙等待下降沿(不依赖下降沿中断, 避免BASEPRI屏蔽丢失) */
  if (echo_rising) {
    /* 忙等待Echo引脚变低, 超时=ECHO_TIMEOUT_MS(30ms) */
    uint32_t wait_start = HAL_GetTick();
    while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_SET) {
      if ((HAL_GetTick() - wait_start) > ECHO_TIMEOUT_MS) {
        /* 超时: 引脚一直为高, 无回波, 记录当前时间(无效数据) */
        echo_end = DWT->CYCCNT;
        echo_done = 1;
        echo_ready_cnt++;
        return 1;
      }
    }
    /* 引脚已变低: 下降沿已发生, 记录时间戳 */
    echo_end = DWT->CYCCNT;
    echo_done = 1;
    echo_falling_cnt++;
    echo_ready_cnt++;
    return 1;
  }

  /* 上升沿还未捕获, 检查是否超时(无回波) */
  if ((HAL_GetTick() - trigger_tick) > ECHO_TIMEOUT_MS) {
    echo_end = echo_start;                              /* 无回波, 无效数据 */
    echo_done = 1;
    echo_ready_cnt++;
    return 1;
  }
  return 0;                                             /* 等待上升沿 */
}

/* HCSR04_GetDistanceRaw: 获取单次原始距离(厘米), 带温度补偿 */
static float HCSR04_GetDistanceRaw(float temp_c)
{
  if (!echo_done) return -1.0f;                         /* 数据未就绪，返回-1 */

  uint32_t ticks = echo_end - echo_start;               /* DWT计数器差值(32位, 自动处理溢出回绕) */
  echo_done = 0;                                        /* 清除标志, 准备下次测量 */

  /* 有效范围校验 */
  if (ticks == 0) {
    raw_distance_diag = 0.0f;                          /* 记录超时/无回波 */
    return -1.0f;                                      /* 超时或无回波，返回-1 */
  }

  /* 温度补偿声速: v = 331.3 + 0.606 × T (m/s), T为水温(°C) */
  /* 温度无效(<-50°C)时使用默认补偿值20°C */
  float temp = (temp_c > -50.0f) ? temp_c : 20.0f;
  float speed_of_sound = SPEED_OF_SOUND_BASE + SPEED_OF_SOUND_COEFF * temp;

  /* 距离计算(动态公式 + 温度补偿):
   * time_us = ticks / (SystemCoreClock / 1e6)
   * dist_cm = time_us × speed_of_sound / 20000  (往返时间/2, cm→m换算)
   * 合并: dist_cm = ticks × 1e6 × speed_of_sound / (SystemCoreClock × 20000) */
  float distance_cm = (float)ticks * 1000000.0f * speed_of_sound
                      / ((float)SystemCoreClock * 20000.0f);

  /* 量程校验 */
  if (distance_cm < DIST_MIN_CM || distance_cm > DIST_MAX_CM) {
    raw_distance_diag = distance_cm;                    /* 始终记录原始距离(含无效值), 用于诊断 */
    return -1.0f;                                       /* 超出量程，视为无效 */
  }
  raw_distance_diag = distance_cm;                      /* 记录有效距离 */
  return distance_cm;                                   /* 返回有效距离(cm) */
}

/* HCSR04_GetDistanceCM: 获取距离(厘米), 5次采样取中值 + 异常值剔除 */
float HCSR04_GetDistanceCM(float temp_c)
{
  float raw = HCSR04_GetDistanceRaw(temp_c);            /* 读取单次原始距离 */

  if (raw < 0.0f) {
    return -1.0f;                                       /* 单次无效, 不参与中值计算 */
  }

  /* 异常值剔除: 与上次滤波值偏差>30%则丢弃, 避免跳变干扰 */
  static float last_valid = 0.0f;
  static uint8_t has_last = 0;
  if (has_last && last_valid > 0.0f) {
    float deviation = (raw > last_valid) ? (raw - last_valid) / last_valid
                                         : (last_valid - raw) / last_valid;
    if (deviation > OUTLIER_THRESHOLD) {
      return last_valid;                                /* 异常值, 返回上次有效值 */
    }
  }

  /* 存入环形采样缓冲区 */
  sample_buf[sample_idx] = raw;
  sample_idx = (sample_idx + 1) % SAMPLE_COUNT;
  if (sample_count < SAMPLE_COUNT) sample_count++;

  raw_distance_cm = raw;                                /* 存储原始距离供OLED调试显示(异常值剔除后) */

  /* 样本不足3个: 直接返回原始值, 避免误用零值填充 */
  if (sample_count < 3) {
    last_valid = raw;
    has_last = 1;
    return raw;
  }

  /* 中值滤波: 仅对已写入的有效样本排序, 排除未初始化的零值干扰 */
  float sorted[SAMPLE_COUNT];
  for (uint8_t i = 0; i < sample_count; i++) {
    sorted[i] = sample_buf[i];
  }
  /* 插入排序(仅排序sample_count个有效元素) */
  for (uint8_t i = 1; i < sample_count; i++) {
    float key = sorted[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }

  /* 取中值: 奇数个取中间, 偶数个取中间两个的平均值 */
  float result;
  if (sample_count % 2 == 1) {
    result = sorted[sample_count / 2];                  /* 奇数: 中间元素 */
  } else {
    result = (sorted[sample_count / 2 - 1] + sorted[sample_count / 2]) / 2.0f; /* 偶数: 中间两元素平均 */
  }
  last_valid = result;
  has_last = 1;
  return result;
}

/* HCSR04_GetWaterLevelM: 获取水位(米), 温度补偿 + 校准偏移 */
float HCSR04_GetWaterLevelM(float temp_c)
{
  float dist_cm = HCSR04_GetDistanceCM(temp_c);  /* 温度补偿距离 */

  if (dist_cm < 0.0f) {                          /* 无效数据 */
    return -1.0f;
  }

  /* 水位 = 容器高度(可校准) + 传感器偏移 - 超声波距离 */
  /* 容器高度防护: 使用局部变量, 不修改全局container_height_cm */
  float ch_m = container_height_cm;
  if (ch_m < 1.0f) {
    ch_m = DEFAULT_CONTAINER_HEIGHT_CM;
  }
  float effective_height = (ch_m / 100.0f) + SENSOR_OFFSET_M;
  float level_m = effective_height - (dist_cm / 100.0f);

  /* 限幅处理 */
  if (level_m < 0.0f)            level_m = 0.0f;
  if (level_m > effective_height) level_m = effective_height;
  return level_m;
}

/* HCSR04_GetWaterLevelCM: 获取水位(厘米), 温度补偿 + 校准偏移, 适配小水杠 */
float HCSR04_GetWaterLevelCM(float temp_c)
{
  float dist_cm = HCSR04_GetDistanceCM(temp_c);  /* 温度补偿距离(超声波到水面) */

  if (dist_cm < 0.0f) {                          /* 无效数据 */
    return -1.0f;
  }

  /* 水位(cm) = 容器高度(cm, 可校准) + 传感器偏移(cm) - 超声波距离(cm) */
  /* 容器高度防护: 使用局部变量, 不修改全局container_height_cm */
  float ch = container_height_cm;
  if (ch < 1.0f) {
    ch = DEFAULT_CONTAINER_HEIGHT_CM;
  }
  float effective_height = ch + (SENSOR_OFFSET_M * 100.0f);
  float level_cm = effective_height - dist_cm;

  /* 限幅处理 */
  if (level_cm < 0.0f)             level_cm = 0.0f;
  if (level_cm > effective_height) level_cm = effective_height;
  return level_cm;
}

/* HCSR04_MeasureBlocking: 全轮询阻塞式单次测距, 返回距离(cm), -1=无效
 * 原理: 触发脉冲后立即轮询Echo引脚, 不依赖任何中断, 不受BASEPRI屏蔽影响
 * 阻塞时间: ≤回波脉宽(2cm=150μs, 9cm=530μs, 400cm=25ms), 9cm量程仅0.5ms
 * 精度: DWT周期计数器记录两沿时间戳, 轮询误差仅数条指令周期(≈0.1μs@160MHz)
 * 温度补偿: 根据temp_c修正声速, 温度无效时使用默认20°C */
float HCSR04_MeasureBlocking(float temp_c)
{
  /* 1. 发送触发脉冲 */
  echo_done = 0;
  echo_rising = 0;
  trigger_tick = HAL_GetTick();
  echo_trig_cnt++;

  TRIG_PORT->BRR  = TRIG_PIN;  /* Trig拉低确保起始状态 */
  delay_us(5);
  TRIG_PORT->BSRR = TRIG_PIN;  /* Trig拉高 */
  delay_us(12);                 /* 保持12μs高电平(≥10μs) */
  TRIG_PORT->BRR  = TRIG_PIN;  /* Trig拉低, 脉冲结束 */

  /* 2. 轮询等待上升沿(带超时), 仅在上升沿后记录精确DWT时间戳 */
  {
    uint32_t timeout = HAL_GetTick() + ECHO_TIMEOUT_MS;
    while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_RESET) {
      if (HAL_GetTick() > timeout) {
        raw_distance_diag = 0.0f;
        return -1.0f;           /* 超时: 无回波, 传感器未连接或超出量程 */
      }
    }
  }
  uint32_t start = DWT->CYCCNT; /* 精确记录上升沿时刻 */
  echo_isr_cnt++;               /* 诊断计数(用ISR计数器表示上升沿检测) */

  /* 3. 轮询等待下降沿(带超时), 仅在下降沿后记录精确DWT时间戳 */
  {
    uint32_t timeout = HAL_GetTick() + ECHO_TIMEOUT_MS;
    while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == GPIO_PIN_SET) {
      if (HAL_GetTick() > timeout) {
        /* 超时: 引脚一直为高, 传感器故障, 记录当前时间(无效数据) */
        raw_distance_diag = 0.0f;
        return -1.0f;
      }
    }
  }
  uint32_t end = DWT->CYCCNT;   /* 精确记录下降沿时刻 */
  echo_falling_cnt++;           /* 诊断计数 */
  echo_ready_cnt++;

  /* 4. 计算距离(带温度补偿) */
  uint32_t ticks = end - start;
  if (ticks == 0) {
    raw_distance_diag = 0.0f;
    return -1.0f;
  }

  float temp = (temp_c > -50.0f) ? temp_c : 20.0f;
  float speed_of_sound = SPEED_OF_SOUND_BASE + SPEED_OF_SOUND_COEFF * temp;
  float distance_cm = (float)ticks * 1000000.0f * speed_of_sound
                      / ((float)SystemCoreClock * 20000.0f);

  raw_distance_diag = distance_cm;

  /* 量程校验 */
  if (distance_cm < DIST_MIN_CM || distance_cm > DIST_MAX_CM) {
    return -1.0f;
  }

  /* 5. 更新中值滤波缓冲区 */
  sample_buf[sample_idx] = distance_cm;
  sample_idx = (sample_idx + 1) % SAMPLE_COUNT;
  if (sample_count < SAMPLE_COUNT) sample_count++;

  raw_distance_cm = distance_cm;
  return distance_cm;
}