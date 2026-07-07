/*
 * edit_param.h - 编辑模式参数修改模块头文件
 *
 * 功能: 通过矩阵键盘修改系统参数(RTC时间、报警阈值等)
 *
 * 编辑流程:
 *   1. 通过PC7按键进入编辑模式
 *   2. '#'键移动光标, 数字键修改值, '*'键确认
 *   3. 当前编辑位闪烁指示
 *
 * 编辑目标:
 *   正常模式(0): RTC日期时间 (年→月→日→时→分→秒, '#'切换)
 *   温度模式(1): 水温上下限
 *   pH模式(3):   pH上下限
 *   浊度模式(2): 浊度阈值
 *   水位模式(4): 水位低阈值, 容器高度
 */

#ifndef __EDIT_PARAM_H
#define __EDIT_PARAM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32u5xx_hal.h"

/* ============ 编辑目标枚举 ============ */
typedef enum {
  EDIT_NONE = 0,      /* 未进入编辑模式 */
  EDIT_RTC,           /* RTC日期时间: 年/月/日/时/分/秒 (通过edit_sub切换) */
  EDIT_TEMP_HIGH,     /* 水温上限 (XX.X °C) */
  EDIT_TEMP_LOW,      /* 水温下限 (XX.X °C) */
  EDIT_PH_HIGH,       /* pH上限   (XX.XX) */
  EDIT_PH_LOW,        /* pH下限   (XX.XX) */
  EDIT_TURB,          /* 浊度阈值 (XXX %) */
  EDIT_WATER_LOW,     /* 水位低阈值 (XX.XX cm) */
  EDIT_CONTAINER_H,   /* 容器高度   (XX.X cm) */
} EditTarget_t;

/* ============ 全局编辑状态变量 ============ */
extern uint8_t      edit_active;   /* 编辑模式激活标志: 1=编辑中, 0=正常 */
extern EditTarget_t edit_target;   /* 当前编辑目标 */
extern uint8_t      edit_cursor;   /* 光标位置(0=最高位) */
extern uint8_t      edit_sub;      /* 子索引: RTC=0~5(年月日时分秒), 双值模式=0上限/1下限 */
extern uint8_t      edit_blink;    /* 闪烁状态(0=显示数字, 1=显示空格) */
extern char         edit_buf[8];   /* 编辑缓冲区(格式化的字符串) */
extern char         edit_buf_hi[8]; /* 上限/最大值缓冲区(双值模式) */
extern char         edit_buf_lo[8]; /* 下限/最小值缓冲区(双值模式) */
extern uint32_t     edit_blink_tick; /* 闪烁时间戳(ms) */

/* ============ RTC编辑变量(供main.c oled_redraw使用) ============ */
extern uint8_t      rtc_year;     /* 编辑中的RTC年(BCD格式, 如0x25=2025) */
extern uint8_t      rtc_month;    /* 编辑中的RTC月(BCD格式) */
extern uint8_t      rtc_day;      /* 编辑中的RTC日(BCD格式) */
extern uint8_t      rtc_hour;     /* 编辑中的RTC时(BCD格式) */
extern uint8_t      rtc_min;      /* 编辑中的RTC分(BCD格式) */
extern uint8_t      rtc_sec;      /* 编辑中的RTC秒(BCD格式) */
extern uint8_t      rtc_save_pending; /* RTC延迟写入标志: 1=main.c下次循环写入 */

/* ============ 函数声明 ============ */

/*
 * EditParam_Enter - 进入编辑模式
 * target: 编辑目标 (EDIT_RTC, EDIT_TEMP_HIGH等)
 * 功能: 初始化编辑缓冲区, 设置光标到第0位
 */
void EditParam_Enter(EditTarget_t target);

/*
 * EditParam_Exit - 退出编辑模式
 * 功能: 将编辑缓冲区的值写回全局参数变量, 清除编辑标志
 */
void EditParam_Exit(void);

/*
 * EditParam_ProcessKey - 处理键盘输入
 * key: 键值 (0x00~0x09=数字, 0xFE='#', 0xFD='*')
 * 返回: 1=需要刷新OLED, 0=无变化
 */
uint8_t EditParam_ProcessKey(uint8_t key);

/*
 * EditParam_GetTargetByMode - 根据当前显示模式获取编辑目标
 * disp_mode: 当前显示模式(0~4)
 * 返回: 对应的EditTarget_t枚举值
 */
EditTarget_t EditParam_GetTargetByMode(uint8_t disp_mode);

/*
 * is_dual_value_target - 判断编辑目标是否为双值模式
 * t: 编辑目标
 * 返回: 1=双值模式(水温/pH, 有上限和下限), 0=单值模式(浊度/水位/RTC)
 */
uint8_t is_dual_value_target(EditTarget_t t);

#ifdef __cplusplus
}
#endif

#endif /* __EDIT_PARAM_H */