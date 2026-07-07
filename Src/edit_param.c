/*
 * edit_param.c - 编辑模式参数修改模块实现
 *
 * 编辑流程:
 *   1. PC7按键 → EditParam_Enter(target) 进入编辑模式
 *   2. '#'键 → 双值模式切换上限/下限, 单值模式移动光标
 *   3. 数字键 → 修改当前位数字, 自动前进到下一位
 *   4. '*'键 → EditParam_Exit() 确认保存并退出
 *
 * 闪烁: 每500ms切换edit_blink, OLED刷新时闪烁位显示数字或空格
 *
 * 双值模式(水温/pH): edit_sub=0编辑上限, edit_sub=1编辑下限
 *   edit_buf_hi/edit_buf_lo分别保存两个值, edit_buf是当前编辑的活动缓冲区
 * 单值模式(浊度/水位): edit_buf保存唯一值
 * RTC模式: edit_sub=0~5依次为年/月/日/时/分/秒
 */

#include "edit_param.h"
#include "rtc.h"
#include "main.h"
#include "keypad.h"            /* KEYPAD_NONE 等宏定义 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>            /* atof, atoi, strtol */

/* ============ 全局编辑状态变量 ============ */
uint8_t      edit_active    = 0;
EditTarget_t edit_target    = EDIT_NONE;
uint8_t      edit_cursor    = 0;
uint8_t      edit_sub       = 0;    /* RTC:0~5; 双值:0=上限/1=下限 */
uint8_t      edit_blink     = 0;
char         edit_buf[8]    = "";
char         edit_buf_hi[8] = "";   /* 上限/最大值缓冲区 */
char         edit_buf_lo[8] = "";   /* 下限/最小值缓冲区 */
uint32_t     edit_blink_tick = 0;

/* ============ 可编辑参数(定义在hcsr04.c, 在此extern引用) ============ */
extern float container_height_cm;    /* 容器高度(cm), 定义在hcsr04.c */

/* ============ 可编辑阈值变量(定义在此, 供main.c引用) ============ */
float    temp_alarm_high_edit = 30.0f;    /* 水温报警上限(°C), 默认30.0 */
float    temp_alarm_low_edit  = 8.0f;     /* 水温报警下限(°C), 默认8.0 */
float    ph_safe_high_edit    = 13.0f;    /* pH安全上限, 默认13.0 */
float    ph_safe_low_edit     = 3.0f;     /* pH安全下限, 默认3.0 */
uint8_t  turb_threshold_edit  = 80;       /* 浊度报警阈值(%), 默认80 */
float    water_level_low_edit = 2.0f;     /* 水位低阈值(cm), 默认2.0 */
float    water_level_high_edit = 8.0f;    /* 水位高阈值(cm), 默认8.0 */

/* ============ RTC编辑变量(供main.c oled_redraw使用) ============ */
uint8_t rtc_year, rtc_month, rtc_day;   /* 编辑中的RTC日期(BCD格式) */
uint8_t rtc_hour, rtc_min, rtc_sec;      /* 编辑中的RTC时间(BCD格式) */
uint8_t rtc_save_pending = 0;            /* RTC延迟写入标志 */

/*
 * is_dual_value_target - 判断编辑目标是否为双值模式(有上限和下限)
 * 双值: 水温(上限/下限), pH(上限/下限), 水位(低阈值/容器高度)
 * 单值: 浊度
 */
uint8_t is_dual_value_target(EditTarget_t t)
{
  return (t == EDIT_TEMP_HIGH || t == EDIT_PH_HIGH || t == EDIT_WATER_LOW);
}

/*
 * get_digit_positions - 获取编辑字符串中所有数字位的位置
 * pos_array: 输出数组, 存储每个可编辑位置在edit_buf中的索引
 * 返回: 可编辑位置的个数
 * 规则: 跳过小数点'.'和空格' '字符
 */
static uint8_t get_digit_positions(uint8_t *pos_array)
{
  uint8_t count = 0;
  uint8_t len = (uint8_t)strlen(edit_buf);
  for (uint8_t i = 0; i < len; i++) {
    if (edit_buf[i] >= '0' && edit_buf[i] <= '9') {
      pos_array[count++] = i;
    }
  }
  return count;
}

/*
 * set_cursor_to_first_digit - 将光标定位到第一个数字位置
 */
static void set_cursor_to_first_digit(void)
{
  uint8_t pos[8];
  uint8_t count = get_digit_positions(pos);
  edit_cursor = (count > 0) ? pos[0] : 0;
}

/*
 * fmt_1dp - 浮点数×10 格式化为 "XX.X" (4字符, 用于水温+容器高度)
 *   30.0 → "30.0", 8.0 → "08.0" (前导零, 避免空格导致编辑错位)
 */
static void fmt_1dp(char *buf, float val)
{
  int v = (int)(val * 10.0f + (val >= 0.0f ? 0.5f : -0.5f));
  int a = (v >= 0) ? v : -v;
  snprintf(buf, 8, "%02d.%01d", v / 10, a % 10);  /* "08.0"格式, 避免前导空格导致编辑错误 */
}

/*
 * fmt_ph - 浮点数×100 格式化为 "XX.XX" (5字符, 用于pH)
 *   13.00 → "13.00", 3.00 → " 3.00"
 */
static void fmt_ph(char *buf, float val)
{
  int v = (int)(val * 100.0f + (val >= 0.0f ? 0.5f : -0.5f));
  int a = (v >= 0) ? v : -v;
  snprintf(buf, 8, "%02d.%02d", v / 100, a % 100);  /* "03.00"格式, 前导零 */
}

/*
 * fmt_water - 浮点数×100 格式化为 "XX.XX" (5字符, 用于水位低阈值)
 *   15.00 → "15.00", 3.00 → "03.00"
 */
static void fmt_water(char *buf, float val)
{
  int v = (int)(val * 100.0f + (val >= 0.0f ? 0.5f : -0.5f));
  int a = (v >= 0) ? v : -v;
  snprintf(buf, 8, "%02d.%02d", v / 100, a % 100);  /* "03.00"格式, 前导零 */
}

/*
 * EditParam_Enter - 进入编辑模式
 * 根据target初始化edit_buf、光标位置和闪烁状态
 * 双值模式同时初始化edit_buf_hi和edit_buf_lo
 */
void EditParam_Enter(EditTarget_t target)
{
  edit_target = target;
  edit_active = 1;
  edit_cursor = 0;
  edit_sub    = 0;
  edit_blink  = 0;
  Keypad_Reset();  /* 清除消抖状态, 避免旧状态干扰 */

  switch (target) {
    case EDIT_RTC:
      /* 读取当前RTC时间日期, 从年(edit_sub=0)开始编辑 */
      {
        RTC_TimeTypeDef st;
        RTC_DateTypeDef sd;
        HAL_RTC_GetTime(&hrtc, &st, RTC_FORMAT_BCD);
        HAL_RTC_GetDate(&hrtc, &sd, RTC_FORMAT_BCD);
        rtc_year  = sd.Year;
        rtc_month = sd.Month;
        rtc_day   = sd.Date;
        rtc_hour  = st.Hours;
        rtc_min   = st.Minutes;
        rtc_sec   = st.Seconds;
      }
      edit_sub = 0;
      sprintf(edit_buf, "%02X", rtc_year);
      break;

    case EDIT_TEMP_HIGH:
      /* 水温双值: 同时初始化上限和下限缓冲区 */
      fmt_1dp(edit_buf_hi, temp_alarm_high_edit);       /* e.g., "30.0" */
      fmt_1dp(edit_buf_lo, temp_alarm_low_edit);        /* e.g., " 8.0" */
      strcpy(edit_buf, edit_buf_hi);
      edit_sub = 0;  /* 0=上限, 1=下限 */
      break;

    case EDIT_TEMP_LOW:
      /* 水温双值: 从下限开始编辑 */
      fmt_1dp(edit_buf_hi, temp_alarm_high_edit);
      fmt_1dp(edit_buf_lo, temp_alarm_low_edit);
      strcpy(edit_buf, edit_buf_lo);
      edit_sub = 1;
      break;

    case EDIT_PH_HIGH:
      /* pH双值: 同时初始化上限和下限缓冲区 */
      fmt_ph(edit_buf_hi, ph_safe_high_edit);           /* e.g., "13.00" */
      fmt_ph(edit_buf_lo, ph_safe_low_edit);            /* e.g., " 3.00" */
      strcpy(edit_buf, edit_buf_hi);
      edit_sub = 0;
      break;

    case EDIT_PH_LOW:
      /* pH双值: 从下限开始编辑 */
      fmt_ph(edit_buf_hi, ph_safe_high_edit);
      fmt_ph(edit_buf_lo, ph_safe_low_edit);
      strcpy(edit_buf, edit_buf_lo);
      edit_sub = 1;
      break;

    case EDIT_TURB:
      /* 浊度单值 */
      snprintf(edit_buf, sizeof(edit_buf), "%3u", turb_threshold_edit);  /* e.g., " 80" */
      break;

    case EDIT_WATER_LOW:
      /* 水位双值: 同时初始化低阈值和容器高度缓冲区 */
      fmt_water(edit_buf_hi, water_level_low_edit);     /* e.g., "15.00" */
      fmt_1dp(edit_buf_lo, container_height_cm);        /* e.g., "30.0" */
      strcpy(edit_buf, edit_buf_hi);
      edit_sub = 0;  /* 0=低阈值, 1=容器高度 */
      break;

    default:
      edit_active = 0;
      edit_target = EDIT_NONE;
      return;
  }

  /* 对于非RTC模式, 将光标定位到第一个数字位置(否则会落在空格上, 按键无效) */
  if (edit_target != EDIT_RTC && edit_active) {
    set_cursor_to_first_digit();
  }
}

/*
 * EditParam_Exit - 退出编辑模式并保存数据
 * 双值模式下同时保存上限和下限
 */
void EditParam_Exit(void)
{
  if (!edit_active) return;

  switch (edit_target) {
    case EDIT_RTC:
      /* RTC写入操作延迟到main.c主循环执行, 避免在此卡死 */
      rtc_save_pending = 1;
      break;

    case EDIT_TEMP_HIGH:
    case EDIT_TEMP_LOW:
      /* 水温双值: 先保存当前编辑缓冲区到对应hi/lo, 再统一写回 */
      if (edit_sub == 0) strcpy(edit_buf_hi, edit_buf);
      else               strcpy(edit_buf_lo, edit_buf);
      temp_alarm_high_edit = (float)atof(edit_buf_hi);
      temp_alarm_low_edit  = (float)atof(edit_buf_lo);
      break;

    case EDIT_PH_HIGH:
    case EDIT_PH_LOW:
      /* pH双值: 先保存当前编辑缓冲区到对应hi/lo, 再统一写回 */
      if (edit_sub == 0) strcpy(edit_buf_hi, edit_buf);
      else               strcpy(edit_buf_lo, edit_buf);
      ph_safe_high_edit = (float)atof(edit_buf_hi);
      ph_safe_low_edit  = (float)atof(edit_buf_lo);
      break;

    case EDIT_WATER_LOW:
      /* 水位双值: 先保存当前编辑缓冲区, 再统一写回 */
      if (edit_sub == 0) strcpy(edit_buf_hi, edit_buf);
      else               strcpy(edit_buf_lo, edit_buf);
      water_level_low_edit = (float)atof(edit_buf_hi);
      container_height_cm   = (float)atof(edit_buf_lo);
      break;

    case EDIT_TURB:
      turb_threshold_edit = (uint8_t)atoi(edit_buf);
      break;

    default:
      break;
  }

  edit_active = 0;
  edit_target = EDIT_NONE;
  edit_cursor = 0;
  edit_sub    = 0;
  Keypad_Reset(); /* 清除消抖状态, 为下次编辑做准备 */
}

/*
 * EditParam_ProcessKey - 处理矩阵键盘输入
 * key: 键值('0'~'9'=ASCII数字, KEYPAD_HASH=0xFE, KEYPAD_STAR=0xFD)
 * 返回: 1=需要刷新OLED, 0=无变化
 *
 * 双值模式(水温/pH): '#'切换上限/下限
 * 单值模式(浊度/水位): '#'循环移动光标到下一个数字位
 * RTC模式: '#'切换到下一个子字段(年→月→日→时→分→秒→年)
 */
uint8_t EditParam_ProcessKey(uint8_t key)
{
  if (!edit_active) return 0;
  if (key == KEYPAD_NONE) return 0;

  /* -------------------- '#'键: 移位/切换上下限 -------------------- */
  if (key == KEYPAD_HASH) {
    if (edit_target == EDIT_RTC) {
      /* RTC模式: '#'切换到下一个子字段 */
      uint8_t val = (uint8_t)strtol(edit_buf, NULL, 16);
      switch (edit_sub) {
        case 0: rtc_year  = val; break;
        case 1: rtc_month = val; break;
        case 2: rtc_day   = val; break;
        case 3: rtc_hour  = val; break;
        case 4: rtc_min   = val; break;
        case 5: rtc_sec   = val; break;
      }
      edit_sub = (edit_sub + 1) % 6;
      switch (edit_sub) {
        case 0: sprintf(edit_buf, "%02X", rtc_year);  break;
        case 1: sprintf(edit_buf, "%02X", rtc_month); break;
        case 2: sprintf(edit_buf, "%02X", rtc_day);   break;
        case 3: sprintf(edit_buf, "%02X", rtc_hour);  break;
        case 4: sprintf(edit_buf, "%02X", rtc_min);   break;
        case 5: sprintf(edit_buf, "%02X", rtc_sec);   break;
      }
      edit_cursor = 0;
      edit_blink = 0;

    } else if (is_dual_value_target(edit_target)) {
      /* 双值模式: '#'切换上限/下限 */
      /* 先保存当前编辑缓冲区 */
      if (edit_sub == 0) strcpy(edit_buf_hi, edit_buf);
      else               strcpy(edit_buf_lo, edit_buf);
      /* 切换到另一个 */
      edit_sub = !edit_sub;
      strcpy(edit_buf, edit_sub ? edit_buf_lo : edit_buf_hi);
      set_cursor_to_first_digit();
      edit_blink = 0;

    } else {
      /* 单值模式: '#'循环移动光标到下一个数字位 */
      uint8_t pos[8];
      uint8_t count = get_digit_positions(pos);
      if (count == 0) return 1;
      uint8_t cur = 0;
      for (uint8_t i = 0; i < count; i++) {
        if (pos[i] == edit_cursor) { cur = i; break; }
      }
      cur = (cur + 1) % count;
      edit_cursor = pos[cur];
      edit_blink = 0;
    }
    return 1;
  }

  /* -------------------- '*'键: 确认并退出编辑 -------------------- */
  if (key == KEYPAD_STAR) {
    if (edit_target == EDIT_RTC) {
      /* 先保存当前子字段的值 */
      uint8_t val = (uint8_t)strtol(edit_buf, NULL, 16);
      switch (edit_sub) {
        case 0: rtc_year  = val; break;
        case 1: rtc_month = val; break;
        case 2: rtc_day   = val; break;
        case 3: rtc_hour  = val; break;
        case 4: rtc_min   = val; break;
        case 5: rtc_sec   = val; break;
      }
    }
    /* 统一退出并保存(双值模式会同时保存上限和下限) */
    EditParam_Exit();
    return 1;
  }

  /* -------------------- 数字键'0'~'9' -------------------- */
  if (key >= '0' && key <= '9') {
    if (edit_target == EDIT_RTC) {
      /* RTC模式: 两位十六进制, 循环0→1 */
      if (edit_cursor < 2) {
        edit_buf[edit_cursor] = (char)key;
        edit_cursor = (edit_cursor + 1) % 2;
        edit_blink = 0;
      }
    } else {
      /* 非RTC模式: 替换光标位置数字, 自动前进到下一位 */
      if (edit_cursor < (uint8_t)strlen(edit_buf)
          && edit_buf[edit_cursor] >= '0'
          && edit_buf[edit_cursor] <= '9') {
        edit_buf[edit_cursor] = (char)key;
        uint8_t pos[8];
        uint8_t count = get_digit_positions(pos);
        if (count > 0) {
          uint8_t cur = 0;
          for (uint8_t i = 0; i < count; i++) {
            if (pos[i] == edit_cursor) { cur = i; break; }
          }
          cur = (cur + 1) % count;
          edit_cursor = pos[cur];
        }
        edit_blink = 0;
      }
    }
    return 1;
  }

  return 0;
}

/*
 * EditParam_GetTargetByMode - 根据显示模式返回对应的编辑目标
 * disp_mode=0: 正常模式 → 编辑RTC时间
 * disp_mode=1: 温度模式 → 编辑水温上下限(默认进上限, '#'可切换到下限)
 * disp_mode=2: 浊度模式 → 编辑浊度阈值(单值)
 * disp_mode=3: pH模式   → 编辑pH上下限(默认进上限, '#'可切换到下限)
 * disp_mode=4: 水位模式 → 编辑水位低阈值(单值)
 */
EditTarget_t EditParam_GetTargetByMode(uint8_t disp_mode)
{
  switch (disp_mode) {
    case 0: return EDIT_RTC;
    case 1: return EDIT_TEMP_HIGH;
    case 2: return EDIT_TURB;
    case 3: return EDIT_PH_HIGH;
    case 4: return EDIT_WATER_LOW;
    default: return EDIT_NONE;
  }
}