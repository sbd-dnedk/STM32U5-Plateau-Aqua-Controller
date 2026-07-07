/*
 * solar_tracker.c - 追光模块实现 (基于DO数字输出, 惯性辅助)
 *
 * 硬件: 两个3脚光敏电阻模块 (VCC/GND/DO) + BDS300舵机，接在PB4 (TIM3_CH1)
 * DO = 数字比较器输出: 1=亮, 0=暗 (通过模块上的电位器调节阈值)
 *
 * 追光逻辑:
 *   左DO=1, 右DO=0 → 左边更亮 → 舵机向左转
 *   左DO=0, 右DO=1 → 右边更亮 → 舵机向右转
 *   左DO=1, 右DO=1 → 两边都饱和 → 沿上次方向惯性继续(最多INERTIA_STEPS步)
 *                      (解决DO模块在亮度接近时两边都输出1的边界问题)
 *   左DO=0, 右DO=0 → 两边都暗 → 停止
 *
 * 去抖: 3次快速采样多数投票，无延迟 (DO模块自带比较器迟滞)
 * 设置 SOLAR_TRACKER_DEBUG=1 绕过夜间模式，方便调试
 * 设置 SOLAR_PRINT_STATE=1 通过串口打印传感器状态，方便诊断
 */
#include "solar_tracker.h"    /* 追光模块头文件 */
#include <stdio.h>            /* printf 串口调试输出 */

/* 设置为1可绕过RTC夜间检查，方便硬件调试 */
#define SOLAR_TRACKER_DEBUG 1
/* 设置为1可每秒通过串口打印传感器状态，方便诊断 */
#define SOLAR_PRINT_STATE   1

extern TIM_HandleTypeDef htim3;   /* TIM3句柄，控制舵机PWM */
extern RTC_HandleTypeDef hrtc;    /* RTC句柄，获取当前时间判断夜间 */

static int16_t  servo_angle = SERVO_HOME_ANGLE; /* 当前舵机角度 (°) */
static uint8_t   servo_manual = 0;             /* 手动模式: 1=手动控制(追光暂停), 0=自动追光 */
static int16_t   servo_manual_angle = 90;      /* 手动目标角度 (°) */
static uint32_t last_track_tick = 0;            /* 上次追光更新的时间戳 */
#if SOLAR_PRINT_STATE
static uint32_t last_print_tick = 0;            /* 上次串口打印的时间戳 */
#endif

/* 读取左光敏模块DO脚: PA5 */
static inline uint8_t read_left(void)  { return HAL_GPIO_ReadPin(KY_018_GPIO_Port, KY_018_Pin); }
/* 读取右光敏模块DO脚: PC3 */
static inline uint8_t read_right(void) { return HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_3); }

/*
 * 快速3次采样去抖: 多数投票 (2/3有效才算有效)
 * 无延迟，DO模块自带比较器迟滞，快速采样即可过滤偶发毛刺
 * 不会阻塞主循环
 */
static uint8_t read_left_debounced(void)   /* 左模块去抖读取 */
{
  uint8_t a = read_left();   /* 第1次采样 */
  uint8_t b = read_left();   /* 第2次采样 */
  uint8_t c = read_left();   /* 第3次采样 */
  return (a + b + c >= 2) ? 1 : 0;  /* 3次中≥2次为1 → 返回1，否则返回0 */
}

static uint8_t read_right_debounced(void)  /* 右模块去抖读取 */
{
  uint8_t a = read_right();  /* 第1次采样 */
  uint8_t b = read_right();  /* 第2次采样 */
  uint8_t c = read_right();  /* 第3次采样 */
  return (a + b + c >= 2) ? 1 : 0;  /* 3次中≥2次为1 → 返回1，否则返回0 */
}

/* 追光模块初始化: 配置GPIO为数字输入，舵机归中 */
void SolarTracker_Init(void)
{
  GPIO_InitTypeDef cfg = {0};       /* GPIO初始化结构体 */
  cfg.Mode = GPIO_MODE_INPUT;       /* 设置为输入模式 */
  cfg.Pull = GPIO_PULLDOWN;         /* 下拉电阻: 无信号时默认为低电平 */

  cfg.Pin = KY_018_Pin;             /* 左光敏模块: PA5 */
  HAL_GPIO_Init(KY_018_GPIO_Port, &cfg);  /* 初始化左模块GPIO */

  cfg.Pin = GPIO_PIN_3;             /* 右光敏模块: PC3 */
  HAL_GPIO_Init(GPIOC, &cfg);       /* 初始化右模块GPIO */

  servo_angle = SERVO_HOME_ANGLE;   /* 舵机角度设为初始位置90° */
  last_track_tick = HAL_GetTick();  /* 记录当前时间戳 */
  /* 设置舵机PWM脉宽: 500us + 角度*2000/180 → 500us~2500us (对应0°~180°) */
  TIM3->CCR1 = 500UL + (uint32_t)servo_angle * 2000UL / 180UL;
}

/* 追光主循环更新: 在主循环while(1)中每次调用 */
void SolarTracker_Update(void)
{
  /* 手动模式: 直接设置舵机到目标角度, 跳过追光逻辑 */
  if (servo_manual) {
    TIM3->CCR1 = 500UL + (uint32_t)servo_manual_angle * 2000UL / 180UL;
    return;
  }

  uint32_t now = HAL_GetTick();     /* 获取当前系统时间戳 */

  /* 读取RTC时间，判断是否进入夜间模式 */
  RTC_TimeTypeDef st;               /* RTC时间结构体 */
  HAL_RTC_GetTime(&hrtc, &st, RTC_FORMAT_BCD);  /* 以BCD格式读取RTC时间 */
  /* 将BCD格式的小时转换为十进制: 高4位*10 + 低4位 */
  uint8_t hour = ((st.Hours >> 4) & 0x03) * 10 + (st.Hours & 0x0F);

  /* 夜间模式: 22:00~6:00 舵机归位 */
  if (hour >= 22 || hour < 6) {
#if !SOLAR_TRACKER_DEBUG  /* 调试模式下跳过夜间归位 */
    if (servo_angle < SERVO_HOME_ANGLE) {        /* 当前角度 < 90° */
      servo_angle += TRACK_STEP;                 /* 向右转回中位 */
      if (servo_angle > SERVO_HOME_ANGLE) servo_angle = SERVO_HOME_ANGLE; /* 不超过90° */
    } else if (servo_angle > SERVO_HOME_ANGLE) { /* 当前角度 > 90° */
      servo_angle -= TRACK_STEP;                 /* 向左转回中位 */
      if (servo_angle < SERVO_HOME_ANGLE) servo_angle = SERVO_HOME_ANGLE; /* 不低于90° */
    }
    TIM3->CCR1 = 500UL + (uint32_t)servo_angle * 2000UL / 180UL; /* 更新PWM */
    last_track_tick = now;  /* 更新时间戳 */
    return;                 /* 夜间模式不执行追光 */
#endif
    /* 调试模式: 继续执行追光逻辑 */
  }

  /* 按固定时间间隔执行追光更新 */
  if (now - last_track_tick < TRACK_INTERVAL_MS) { /* 距离上次更新不足TRACK_INTERVAL_MS */
    return;   /* 未到更新时间，直接返回 */
  }
  last_track_tick = now;  /* 更新时间戳 */

  uint8_t left  = read_left_debounced();   /* 读取左模块(去抖后) */
  uint8_t right = read_right_debounced();  /* 读取右模块(去抖后) */

#if SOLAR_PRINT_STATE
  if (now - last_print_tick >= 1000) {  /* 每秒打印一次 */
    last_print_tick = now;              /* 更新打印时间戳 */
    printf("[Solar] L=%d R=%d angle=%d\r\n", left, right, servo_angle); /* 串口输出状态 */
  }
#endif

  /*
   * DO差分追光 + 惯性机制:
   *   L=1,R=0 → 左边更亮 → 左转 (重置惯性)
   *   L=0,R=1 → 右边更亮 → 右转 (重置惯性)
   *   L=1,R=1 → 两边都饱和 → 沿上次方向惯性继续，最多INERTIA_STEPS步
   *             (解决DO模块在亮度相近时两边都输出1的边界问题)
   *   L=0,R=0 → 两边都暗 → 停止，重置惯性
   */
  static int8_t  last_dir = 0;  /* 上次转动方向: 1=左转, -1=右转, 0=停止 */
  static uint8_t inertia  = 0;  /* 惯性步数计数器 */

  if (left && !right) {          /* 左边亮，右边暗 → 左转 */
    last_dir = 1;                /* 记录方向: 向左 */
    inertia  = 0;                /* 重置惯性计数 */
    servo_angle += TRACK_STEP;   /* 舵机角度增加 */
    if (servo_angle > 180) servo_angle = 180;  /* 限幅: 不超过180° */
  } else if (!left && right) {   /* 左边暗，右边亮 → 右转 */
    last_dir = -1;               /* 记录方向: 向右 */
    inertia  = 0;                /* 重置惯性计数 */
    servo_angle -= TRACK_STEP;   /* 舵机角度减小 */
    if (servo_angle < 0) servo_angle = 0;      /* 限幅: 不低于0° */
  } else if (left && right) {    /* 两边都饱和(都=1) → 惯性继续 */
    /* 沿上次方向继续试探，最多INERTIA_STEPS步 */
    if (last_dir != 0 && inertia < INERTIA_STEPS) {
      inertia++;                 /* 惯性步数+1 */
      servo_angle += last_dir * TRACK_STEP;     /* 沿上次方向移动 */
      if (servo_angle > 180) servo_angle = 180; /* 限幅: 不超过180° */
      if (servo_angle < 0)   servo_angle = 0;   /* 限幅: 不低于0° */
    }
    /* 惯性步数已用完或没有上次方向 → 停止 */
  } else {                       /* 两边都暗(都=0) → 停止 */
    last_dir = 0;                /* 清除方向 */
    inertia  = 0;                /* 重置惯性计数 */
  }

  /* 更新舵机PWM脉宽: 角度→脉宽 500us~2500us */
  TIM3->CCR1 = 500UL + (uint32_t)servo_angle * 2000UL / 180UL;
}

/*
 * 手动设置舵机角度: 进入手动模式, 追光自动暂停
 * angle: 目标角度(°), 范围0~180, 超出自动限幅
 * 恢复自动追光: 调用 SolarTracker_SetManualAngle(-1)
 */
void SolarTracker_SetManualAngle(int16_t angle)
{
  if (angle < 0) {
    servo_manual = 0;              /* 负值: 退出手动模式, 恢复自动追光 */
    return;
  }
  if (angle > 180) angle = 180;   /* 上限限幅 */
  if (angle < 0)   angle = 0;     /* 下限限幅 */
  servo_manual_angle = angle;     /* 保存目标角度 */
  servo_manual = 1;               /* 进入手动模式 */
}