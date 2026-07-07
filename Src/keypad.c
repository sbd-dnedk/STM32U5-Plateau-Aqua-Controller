/*
 * keypad.c - 3x4矩阵键盘扫描驱动实现
 *
 * 扫描策略 (行驱动/列读取):
 *   1. 将所有行置高
 *   2. 依次将一行拉低, 短暂延时后读取3列
 *   3. 列读到低电平→该行该列交叉点的按键被按下
 *   4. 返回键值(数字'0'~'9', '#', '*', 或NONE)
 *
 * 消抖: 连续2次读相同键→确认按下; 连续2次读NONE→确认释放
 * 看门狗: 按键持续超过1秒未释放则强制重置消抖状态
 */

#include "keypad.h"
#include "gpio.h"

/* 行端口和引脚数组(按行0~行3顺序, 输出驱动) */
static GPIO_TypeDef* row_ports[4] = {
  KEYPAD_ROW1_GPIO_Port, KEYPAD_ROW2_GPIO_Port,
  KEYPAD_ROW3_GPIO_Port, KEYPAD_ROW4_GPIO_Port
};
static uint16_t row_pins[4] = {
  KEYPAD_ROW1_Pin, KEYPAD_ROW2_Pin,
  KEYPAD_ROW3_Pin, KEYPAD_ROW4_Pin
};

/* 列端口和引脚数组(按列0~列2顺序, 输入读取) */
static GPIO_TypeDef* col_ports[3] = {
  KEYPAD_COL1_GPIO_Port, KEYPAD_COL2_GPIO_Port, KEYPAD_COL3_GPIO_Port
};
static uint16_t col_pins[3] = {
  KEYPAD_COL1_Pin, KEYPAD_COL2_Pin, KEYPAD_COL3_Pin
};

/*
 * 键值映射表 key_map[row][col]
 * 行0=PC6, 行1=PC8, 行2=PC9, 行3=PC10
 * 列0=PC11, 列1=PC12, 列2=PC1
 * 布局:
 *   [1] [2] [3]   ← 行0
 *   [4] [5] [6]   ← 行1
 *   [7] [8] [9]   ← 行2
 *   [#] [0] [*]   ← 行3
 */
static const uint8_t key_map[4][3] = {
  { '1',      '2',      '3'      },  /* 行0: PC6 */
  { '4',      '5',      '6'      },  /* 行1: PC8 */
  { '7',      '8',      '9'      },  /* 行2: PC9 */
  { KEYPAD_HASH, '0', KEYPAD_STAR }  /* 行3: PC10, #=0xFE, *=0xFD */
};

/*
 * Keypad_Scan - 扫描矩阵键盘(带双向消抖+看门狗)
 * 扫描方式: 行输出驱动 → 依次拉低每行, 读取3列输入
 * 返回: 键值(数字'0'~'9', KEYPAD_HASH=0xFE, KEYPAD_STAR=0xFD, KEYPAD_NONE=0xFF)
 * 消抖策略:
 *   - 按下消抖: 连续2次读到相同非NONE键值才确认
 *   - 释放消抖: 连续2次读到NONE才确认释放(避免弹跳导致的重复触发)
 * 看门狗: 按键持续超过1秒未释放则强制重置消抖状态
 */
uint8_t Keypad_Scan(void)
{
  static uint8_t  last_key     = KEYPAD_NONE;  /* 上次扫描键值 */
  static uint8_t  stable       = KEYPAD_NONE;  /* 稳定的键值(连续2次相同) */
  static uint8_t  released     = 1;            /* 按键是否已释放 */
  static uint8_t  release_cnt  = 0;            /* 释放消抖计数: 连续读到NONE的次数 */
  static uint32_t hold_tick    = 0;            /* 按键持续按下的起始时间戳(ms) */
  static uint8_t  wdt_recovery = 0;            /* 看门狗恢复标志 */
  uint8_t         raw          = KEYPAD_NONE;  /* 本次原始扫描结果 */

  /* ===== 步骤1: 行驱动/列读取扫描 ===== */
  /* 依次将每行拉低, 然后读取3列电平 */
  for (uint8_t row = 0; row < 4; row++) {
    /* 将当前行拉低 */
    HAL_GPIO_WritePin(row_ports[row], row_pins[row], GPIO_PIN_RESET);
    /* 延时约12.5us, 确保IO电平稳定 */
    for (volatile uint32_t d = 0; d < 2000; d++) { __NOP(); }

    /* 读取3列: 如果某列读到低电平, 说明该行该列交叉处按键按下 */
    for (uint8_t col = 0; col < 3; col++) {
      if (HAL_GPIO_ReadPin(col_ports[col], col_pins[col]) == GPIO_PIN_RESET) {
        raw = key_map[row][col];
        /* 恢复当前行为高电平, 退出扫描 */
        HAL_GPIO_WritePin(row_ports[row], row_pins[row], GPIO_PIN_SET);
        goto scan_done;
      }
    }
    /* 无按键按下, 恢复当前行为高电平, 继续扫描下一行 */
    HAL_GPIO_WritePin(row_ports[row], row_pins[row], GPIO_PIN_SET);
  }

scan_done:

  /* ===== 步骤2: 看门狗超时恢复 ===== */
  if (!released) {
    uint32_t now = HAL_GetTick();
    if (now - hold_tick > 1000) {  /* 1秒超时 */
      released    = 1;
      release_cnt = 0;
      last_key    = KEYPAD_NONE;
      stable      = KEYPAD_NONE;
      wdt_recovery = 1;
    }
  }

  /* ===== 步骤3: 看门狗恢复保护 ===== */
  if (wdt_recovery) {
    if (raw == KEYPAD_NONE) {
      release_cnt++;
      if (release_cnt >= 2) {
        wdt_recovery = 0;
        release_cnt  = 0;
      }
    } else {
      release_cnt = 0;
    }
    return KEYPAD_NONE;
  }

  /* ===== 步骤4: 双向消抖处理 ===== */
  if (raw == KEYPAD_NONE) {
    /* 读到NONE: 执行释放消抖 → 需连续2次NONE才确认释放 */
    release_cnt++;
    if (release_cnt >= 2) {
      /* 确认释放: 重置所有状态 */
      released    = 1;
      release_cnt = 0;
      last_key    = KEYPAD_NONE;
      stable      = KEYPAD_NONE;
    }
    /* 尚未释放: 仍保留last_key, 等待更多NONE */
    return KEYPAD_NONE;
  }

  /* 读到非NONE值 → 清零释放计数 */
  release_cnt = 0;

  if (!released) {
    /* 上次按键未释放, 等待松手 */
    last_key = raw;
    return KEYPAD_NONE;
  }

  /* 按下消抖: 连续2次读到相同键值才确认 */
  if (raw == last_key) {
    if (stable != raw) {
      stable      = raw;
      released    = 0;
      release_cnt = 0;
      hold_tick   = HAL_GetTick();
      last_key    = KEYPAD_NONE;
      return raw;  /* 确认有效按键 */
    }
  } else {
    last_key = raw;
    stable   = KEYPAD_NONE;
  }

  return KEYPAD_NONE;
}

/*
 * Keypad_Reset - 重置消抖状态
 * 进入/退出编辑模式时调用, 确保状态干净
 */
void Keypad_Reset(void)
{
  /* 通过两次连续扫描来自然地重置静态变量, 
     第一次读到NONE就会自动重置所有状态 */
  Keypad_Scan();
  Keypad_Scan();
}