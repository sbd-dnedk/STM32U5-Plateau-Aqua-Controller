/*
 * main.c - 鱼塘多传感器监测系统 主程序
 * 创建者: 张雄
 * 创建日期: 2026年
 *
 * 硬件平台: NUCLEO-U545RE-Q  STM32U545RET6Q  PLL 160MHz
 * 开发环境: STM32CubeIDE, HAL库
 *
 * 传感器:
 *   DS18B20(PA0)    = 水温传感器 (1-Wire单总线)
 *   PH-4502C(PC0)   = pH值传感器 (ADC1_IN1)
 *   TS-300B(PC2)    = 浊度传感器 (ADC1_IN3)
 *   水位传感器(PA1)  = 接触式水位传感器 (ADC1_IN6，检测最高水位)
 *   HC-SR04(PA4/PB0)= 超声波测距水位传感器 (Trig=PA4, Echo=PB0)
 *   左光敏模块(PA5)  = 追光左侧 DO数字输出
 *   右光敏模块(PC3)  = 追光右侧 DO数字输出
 *   BDS300舵机(PB4)  = 追光转动 TIM3_CH1 PWM
 *
 * 按键:
 *   PA2  = 注水按键 (按一下注水，再按一下停止)
 *   PA3  = 增氧按键 (按一下增氧，再按一下停止)
 *   PA6  = 消音按键 (按下消音，报警解除后自动恢复)
 *   PB8  = 温度显示模式切换 (正常↔温度详情)
 *   PB13 = 浊度显示模式切换 (正常↔浊度详情)
 *   PB14 = pH显示模式切换 (正常↔pH详情)
 *   PB15 = 水位显示模式切换 (正常↔水位详情)
 *
 * 执行器:
 *   PB3  = 注水泵继电器 (开漏输出, 低电平=注水)
 *   PB10 = 增氧气泵继电器 (开漏输出, 低电平=增氧)
 *   PB5  = 蜂鸣器
 *
 * OLED: SSD1306 128x64 I2C1 (PB6=SCL, PB7=SDA)
 *
 * 显示模式:
 *   0 = 正常模式(显示报警信息，按优先级: 水温>pH>水位>浊度)
 *   1 = 温度详情(显示水温数值和报警原因)
 *   2 = 浊度详情(显示浊度百分比和报警状态)
 *   3 = pH详情(显示pH数值和报警原因)
 *   4 = 水位详情(显示水位数值和报警原因: 过低/过高)
 *
 * 报警条件:
 *   水温: <-999(传感器故障) 或 <8°C 或 >30°C
 *   pH:   <3.0 或 >13.0
 *   浊度: ADC < 820 (水质浑浊，ADC值越小浊度越高)
 *   水位低: HC-SR04超声波水位 < 0.50m
 *   水位高: Water Sensor接触式传感器 ADC > 2500 (水接触传感器)
 *
 * 主循环策略:
 *   每次循环采集一组传感器数据，放入8元素环形缓冲区
 *   计算8次采样的平均值，减少噪声
 *   非阻塞DS18B20读取(状态机)，不阻塞主循环
 *   每秒刷新OLED显示
 *   每20ms更新追光模块
 *   每500ms翻转绿色LED
 */
#include "main.h"          /* 主头文件：引脚定义、阈值宏、HAL库引用 */
#include "adc.h"           /* ADC驱动头文件：hadc1句柄声明 */
#include "i2c.h"           /* I2C驱动头文件：hi2c1句柄声明(OLED通信) */
#include "icache.h"        /* ICACHE缓存头文件：指令缓存初始化 */
#include "rtc.h"           /* RTC实时时钟头文件：hrtc句柄声明 */
#include "gpio.h"          /* GPIO驱动头文件：引脚初始化函数 */
#include "tim.h"           /* 定时器驱动头文件：htim3句柄声明(舵机PWM) */

#include "buzzer.h"        /* 蜂鸣器驱动头文件：Buzzer_Init/Buzzer_On/Buzzer_Off */
#include "oled.h"          /* OLED显示驱动头文件：OLED_Init/OLED_Clear/OLED_ShowString等 */
#include "ds18b20.h"       /* DS18B20温度传感器驱动头文件：非阻塞读取接口 */
#include "hcsr04.h"        /* HC-SR04超声波测距驱动头文件：水位测量 */
#include "solar_tracker.h" /* 追光模块驱动头文件：SolarTracker_Init/SolarTracker_Update */
#include "keypad.h"          /* 矩阵键盘驱动头文件：Keypad_Scan */
#include "edit_param.h"      /* 编辑模式头文件：EditParam_Enter/EditParam_Exit/EditParam_ProcessKey */
#include <string.h>            /* strlen, strncmp 等字符串函数 */

COM_InitTypeDef BspCOMInit;                      /* 串口初始化结构体(全局变量，BSP_COM_Init使用) */

uint32_t buf_turb[8], buf_water[8], buf_ph[8];   /* 传感器数据环形缓冲区：浊度[8], 水位[8], pH[8] */
uint8_t  idx;                                     /* 环形缓冲区当前写入索引 (0~7循环) */
float    temperature = -999.0f;                   /* 当前水温(°C)，-999.0表示传感器未读数/故障 */
float    ph_value    = 7.0f;                      /* 当前pH值，默认中性7.0 */
float    turb_pct    = 0.0f;                      /* 当前浊度百分比(%)，0=最清，100=最浊 */
float    water_level_cm = 0.0f;                    /* 当前水位(厘米)，HC-SR04超声波测量 */
uint8_t  hcsr04_fail_count = 0;                   /* HC-SR04连续无效计数: 连续无效超过25次(5秒)判定传感器故障 */

/* 可编辑阈值变量(定义在edit_param.c, 在此extern引用) */
extern float    temp_alarm_high_edit;  /* 水温报警上限(°C), 默认30.0 */
extern float    temp_alarm_low_edit;   /* 水温报警下限(°C), 默认8.0 */
extern float    ph_safe_high_edit;     /* pH安全上限, 默认13.0 */
extern float    ph_safe_low_edit;      /* pH安全下限, 默认3.0 */
extern uint8_t  turb_threshold_edit;   /* 浊度报警阈值(%), 默认80 */
extern float    water_level_low_edit;  /* 水位低阈值(cm), 默认1.0 */
extern float    water_level_high_edit; /* 水位高阈值(cm), 默认7.0 */
extern float    container_height_cm;    /* 容器高度(cm), 默认9.0, 可校准 */
extern float    raw_distance_cm;        /* HC-SR04原始距离(cm), 用于显示 */
extern float    raw_distance_diag;      /* HC-SR04原始距离(cm, 含无效值), 用于诊断 */
extern volatile uint32_t echo_falling_cnt; /* 下降沿捕获总次数(诊断用) */

void SystemClock_Config(void);                    /* 系统时钟配置函数声明(在main.c后部实现) */
static void SystemPower_Config(void);             /* 系统电源配置函数声明(static，仅本文件内调用) */

/*
 * ADC单通道读取函数 (static，仅本文件内调用)
 * 每次读取前动态配置通道，启动ADC，等待转换完成，读取结果
 * 使用单次转换模式，每次切换通道后手动触发一次转换
 * ch:  ADC通道号 (如 ADC_CHANNEL_1 = PC0/pH, ADC_CHANNEL_3 = PC2/浊度, ADC_CHANNEL_6 = PA1/水位)
 * 返回: 12位ADC原始值 (0~4095)
 */
static uint32_t adc_read(uint32_t ch)             /* 参数ch: ADC通道号 */
{
  ADC_ChannelConfTypeDef cfg = {0};               /* ADC通道配置结构体，先全部清零 */
  cfg.Channel = ch;                               /* 设置要转换的ADC通道号 */
  cfg.Rank = ADC_REGULAR_RANK_1;                  /* 常规序列优先级: 第1位(单通道扫描) */
  cfg.SamplingTime = ADC_SAMPLETIME_5CYCLES;      /* 采样时间: 5个ADC时钟周期(快速采样，提高主循环响应) */
  cfg.SingleDiff = ADC_SINGLE_ENDED;              /* 单端输入模式(非差分) */
  HAL_ADC_ConfigChannel(&hadc1, &cfg);            /* 配置ADC1通道参数 */
  HAL_ADC_Start(&hadc1);                          /* 启动ADC1开始转换 */
  HAL_ADC_PollForConversion(&hadc1, 10);          /* 等待转换完成，超时10ms(ADC转换仅需μs级，10ms足够) */
  uint32_t v = HAL_ADC_GetValue(&hadc1);          /* 读取ADC1转换结果(12位，0~4095) */
  HAL_ADC_Stop(&hadc1);                           /* 停止ADC1(为下次切换通道做准备) */
  return v;                                       /* 返回ADC原始值 */
}

/*
 * OLED屏幕刷新函数 (static，仅本文件内调用)
 * 根据当前显示模式绘制不同的界面内容
 * disp_mode: 显示模式 (0=正常报警, 1=温度详情, 2=浊度详情, 3=pH详情, 4=水位详情)
 * temp:      当前水温值 (°C)
 * ph:        当前pH值
 * turb:      当前浊度百分比 (%)
 * temp_a:    水温报警标志 (1=报警, 0=正常)
 * ph_a:      pH报警标志 (1=报警, 0=正常)
 * water_a:   水位报警标志 (1=报警, 0=正常)
 * water_level: 当前水位值 (cm)
 * turb_a:    浊度报警标志 (1=报警, 0=正常)
 */
static void oled_redraw(uint8_t disp_mode, float temp, float ph, float turb,
    uint8_t temp_a, uint8_t ph_a, uint8_t water_a, uint8_t turb_a, float water_level,
    uint8_t water_low, uint8_t pump_state, uint8_t hcsr04_fault, uint8_t water_high,
    uint8_t hour, uint8_t min, uint8_t sec, uint8_t year, uint8_t month, uint8_t date,
    uint8_t air_pump_state)
{
  /* 去除预清除行，直接在原位置覆写内容，消除闪烁 */
  /* 每个显示模式的行尾都已包含空格填充，确保覆盖旧内容 */

  char buf[20];                                   /* 字符串格式化缓冲区(20字节足够显示日期时间) */

  /* ============ 编辑模式显示 ============ */
  if (edit_active) {
    /* RTC编辑: 日期时间行显示光标闪烁 */
    if (edit_target == EDIT_RTC) {
      uint8_t yl = rtc_year, ml = rtc_month, dl = rtc_day;
      uint8_t hl = rtc_hour, mil = rtc_min, sl = rtc_sec;
      char yy_str[3], mm_str[3], dd_str[3];
      char hh_str[3], min_str[3], ss_str[3];

      /* 年: 当前子字段显示edit_buf并闪烁光标, 其他子字段显示原始值 */
      if (edit_sub == 0) {
        yy_str[0] = edit_buf[0];
        yy_str[1] = edit_buf[1];
        if (edit_blink) yy_str[edit_cursor] = ' ';
      } else { sprintf(yy_str, "%02X", yl); }
      yy_str[2] = '\0';

      /* 月 */
      if (edit_sub == 1) {
        mm_str[0] = edit_buf[0];
        mm_str[1] = edit_buf[1];
        if (edit_blink) mm_str[edit_cursor] = ' ';
      } else { sprintf(mm_str, "%02X", ml); }
      mm_str[2] = '\0';

      /* 日 */
      if (edit_sub == 2) {
        dd_str[0] = edit_buf[0];
        dd_str[1] = edit_buf[1];
        if (edit_blink) dd_str[edit_cursor] = ' ';
      } else { sprintf(dd_str, "%02X", dl); }
      dd_str[2] = '\0';
      snprintf(buf, sizeof(buf), "20%s-%s-%s", yy_str, mm_str, dd_str);
      OLED_ShowString(0, 0, buf);
      OLED_ShowString(80, 0, "      ");          /* 清空日期行右侧(6空格=48px, col80~127) */

      /* 时 */
      if (edit_sub == 3) {
        hh_str[0] = edit_buf[0];
        hh_str[1] = edit_buf[1];
        if (edit_blink) hh_str[edit_cursor] = ' ';
      } else { sprintf(hh_str, "%02X", hl); }
      hh_str[2] = '\0';

      /* 分 */
      if (edit_sub == 4) {
        min_str[0] = edit_buf[0];
        min_str[1] = edit_buf[1];
        if (edit_blink) min_str[edit_cursor] = ' ';
      } else { sprintf(min_str, "%02X", mil); }
      min_str[2] = '\0';

      /* 秒 */
      if (edit_sub == 5) {
        ss_str[0] = edit_buf[0];
        ss_str[1] = edit_buf[1];
        if (edit_blink) ss_str[edit_cursor] = ' ';
      } else { sprintf(ss_str, "%02X", sl); }
      ss_str[2] = '\0';
      snprintf(buf, sizeof(buf), "%s:%s:%s", hh_str, min_str, ss_str);
      OLED_ShowString(0, 2, buf);
      OLED_ShowString(64, 2, "        ");

      OLED_ShowString(0, 4, "编辑:日期时间    ");  /* 行3=页4-5 */
      /* 清空行4(页6-7): OLED_ShowString用16px字体, 必须用偶数页 */
      OLED_ShowString(0, 6, "                ");
    } else {
      /* 非RTC编辑: 日期时间沿用上次普通显示的内容, 不再重复写页0和页2以防止闪烁 */

      const char *units[] = { "", "", "℃", "℃", "", "", "%", "cm", "cm" };
      const char *u = (edit_target < 9) ? units[edit_target] : "";
      uint8_t is_dual = is_dual_value_target(edit_target);

      /* 只在编辑目标变化时重写汉字标签和日期时间, 避免每帧刷新闪烁 */
      {
        static EditTarget_t last_label_target = EDIT_NONE;
        if (edit_target != last_label_target) {
          last_label_target = edit_target;

          /* 页0/2日期时间: 写一次确保缓冲区正确, 之后不再刷新 */
          snprintf(buf, sizeof(buf), "20%02X-%02X-%02X", year, month, date);
          OLED_ShowString(0, 0, buf);
          OLED_ShowString(80, 0, "      ");
          snprintf(buf, sizeof(buf), "%02X:%02X:%02X", hour, min, sec);
          OLED_ShowString(0, 2, buf);
          OLED_ShowString(80, 2, "      ");

          if (is_dual) {
            /* --- 第4行: 上限标签 --- */
            switch (edit_target) {
              case EDIT_TEMP_HIGH: case EDIT_TEMP_LOW:
                OLED_ShowChinese(0,  4, CHN_水); OLED_ShowChinese(16, 4, CHN_温);
                OLED_ShowChinese(32, 4, CHN_上); OLED_ShowChinese(48, 4, CHN_限);
                break;
              case EDIT_PH_HIGH: case EDIT_PH_LOW:
                OLED_ShowString(0,  4, "pH");
                OLED_ShowChinese(16, 4, CHN_上); OLED_ShowChinese(32, 4, CHN_限);
                break;
              case EDIT_WATER_LOW:
                OLED_ShowChinese(0,  4, CHN_水); OLED_ShowChinese(16, 4, CHN_位);
                OLED_ShowChinese(32, 4, CHN_低); OLED_ShowChinese(48, 4, CHN_阙);
                break;
              default: break;
            }
            /* --- 第6行: 下限标签 --- */
            switch (edit_target) {
              case EDIT_TEMP_HIGH: case EDIT_TEMP_LOW:
                OLED_ShowChinese(0,  6, CHN_水); OLED_ShowChinese(16, 6, CHN_温);
                OLED_ShowChinese(32, 6, CHN_下); OLED_ShowChinese(48, 6, CHN_限);
                break;
              case EDIT_PH_HIGH: case EDIT_PH_LOW:
                OLED_ShowString(0,  6, "pH");
                OLED_ShowChinese(16, 6, CHN_下); OLED_ShowChinese(32, 6, CHN_限);
                break;
              case EDIT_WATER_LOW:
                OLED_ShowChinese(0,  6, CHN_高); OLED_ShowChinese(16, 6, CHN_度);
                OLED_ShowString(32, 6, "H:  ");                /* "高度H:" */
                break;
              default: break;
            }
          } else {
            /* --- 第4行: 单值标签 --- */
            switch (edit_target) {
              case EDIT_TURB:
                OLED_ShowChinese(0,  4, CHN_浊); OLED_ShowChinese(16, 4, CHN_度);
                OLED_ShowChinese(32, 4, CHN_阙); OLED_ShowChinese(48, 4, CHN_值);
                break;
              default: break;
            }
          }
        }
      }

      if (is_dual) {
        /* ========== 双值模式: 第4行上限值 + 第6行下限值 ========== */

        /* --- 第4行: 上限值(edit_sub==0时闪烁) --- */
        {
          uint8_t name_cols = 64;                            /* 默认水温: 4个中文=64px */
          if (edit_target == EDIT_PH_HIGH || edit_target == EDIT_PH_LOW)
            name_cols = 48;                                  /* pH: "pH"2ASCII+两中文=48px */
          OLED_ShowString(name_cols, 4, ":");
          const char *v = (edit_sub == 0) ? edit_buf : edit_buf_hi;
          uint8_t blink_on = (edit_sub == 0) && edit_blink;
          uint8_t x = name_cols + 8;
          uint8_t len = (uint8_t)strlen(v);
          for (uint8_t i = 0; i < len; i++) {
            if (i == edit_cursor && blink_on) {
              OLED_ShowString(x, 4, " ");
            } else {
              char s[2] = {v[i], '\0'};
              OLED_ShowString(x, 4, s);
            }
            x += 8;
          }
          OLED_ShowString(x, 4, u);
          uint8_t u_l = (uint8_t)strlen(u);
          uint8_t end_x = x + u_l * 8;
          if (end_x < 128) {
            uint8_t n = (128 - end_x) / 8;
            char clr[17] = "                ";
            clr[n] = '\0';
            OLED_ShowString(end_x, 4, clr);
          }
        }

        /* --- 第6行: 下限值(edit_sub==1时闪烁) --- */
        {
          uint8_t name_cols = 64;                            /* 默认水温 */
          if (edit_target == EDIT_PH_HIGH || edit_target == EDIT_PH_LOW)
            name_cols = 48;                                  /* pH */
          else if (edit_target == EDIT_WATER_LOW)
            name_cols = 48;                                  /* "高度H:"=2中文+2ASCII=48px */
          OLED_ShowString(name_cols, 6, ":");
          const char *v = (edit_sub == 1) ? edit_buf : edit_buf_lo;
          uint8_t blink_on = (edit_sub == 1) && edit_blink;
          uint8_t x = name_cols + 8;
          uint8_t len = (uint8_t)strlen(v);
          for (uint8_t i = 0; i < len; i++) {
            if (i == edit_cursor && blink_on) {
              OLED_ShowString(x, 6, " ");
            } else {
              char s[2] = {v[i], '\0'};
              OLED_ShowString(x, 6, s);
            }
            x += 8;
          }
          OLED_ShowString(x, 6, u);
          uint8_t u_l = (uint8_t)strlen(u);
          uint8_t end_x = x + u_l * 8;
          if (end_x < 128) {
            uint8_t n = (128 - end_x) / 8;
            char clr[17] = "                ";
            clr[n] = '\0';
            OLED_ShowString(end_x, 6, clr);
          }
        }

        /* 行4(页6-7)=下限, OLED_ShowString(页6)已覆盖全行, 无需额外清除 */

      } else {
        /* ========== 单值模式(浊度/水位): 第4行显示当前值 ========== */

        OLED_ShowString(64, 4, ":");
        uint8_t x = 72;
        uint8_t len = (uint8_t)strlen(edit_buf);
        for (uint8_t i = 0; i < len; i++) {
          if (i == edit_cursor && edit_blink) {
            OLED_ShowString(x, 4, " ");
          } else {
            char s[2] = {edit_buf[i], '\0'};
            OLED_ShowString(x, 4, s);
          }
          x += 8;
        }
        OLED_ShowString(x, 4, u);
        uint8_t u_l = (uint8_t)strlen(u);
        uint8_t end_x = x + u_l * 8;
        if (end_x < 128) {
          uint8_t n = (128 - end_x) / 8;
          char clr[17] = "                ";
          clr[n] = '\0';
          OLED_ShowString(end_x, 4, clr);
        }
        /* 清空行4(页6-7): OLED_ShowString用16px字体, 必须用偶数页 */
        OLED_ShowString(0, 6, "                ");
      }
    }
    return;
  }
  /* ============ 编辑模式显示结束 ============ */

  /* 显示日期: 格式 20YY-MM-DD (参数由主循环RTC读取传入, 避免重复读取) */
  snprintf(buf, sizeof(buf), "20%02X-%02X-%02X", year, month, date);
  OLED_ShowString(0, 0, buf);                     /* OLED第0行(最顶部)显示日期 */

  /* 显示时间: 格式 HH:MM:SS */
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X", hour, min, sec);
  OLED_ShowString(0, 2, buf);                     /* OLED第2行显示时间 */
  OLED_ShowString(64, 2, "        ");             /* 清空时间行右侧(8个空格=64像素, col64~127) */

  if (disp_mode == 1) {                           /* 显示模式1: 温度详情 */
    /* ===== 温度详情模式 ===== */
    OLED_ShowChinese(0, 4, CHN_水);               /* 第4行第0列: 显示"水" */
    OLED_ShowChinese(16, 4, CHN_温);              /* 第4行第16列: 显示"温" → 合起来"水温" */
    OLED_ShowString(32, 4, ":");                  /* 第4行第32列: 显示冒号":" */
    OLED_ShowFloat(40, 4, temp, 1);               /* 第4行第40列: 显示温度值(1位小数) */
    OLED_ShowChinese(80, 4, CHN_摄);              /* 第4行第80列: 显示"摄" */
    OLED_ShowChinese(96, 4, CHN_氏);              /* 第4行第96列: 显示"氏" */
    OLED_ShowChinese(112, 4, CHN_度);             /* 第4行第112列: 显示"度" → 合起来"摄氏度" */

    if (temp_a) {                                 /* 温度报警时显示具体报警原因 */
      OLED_ShowChinese(0, 6, CHN_温);             /* 第6行第0列: 显示"温" */
      OLED_ShowChinese(16, 6, CHN_度);            /* 第6行第16列: 显示"度" → 合起来"温度" */
      if (temp <= -999.0f) {                      /* 传感器故障: 温度值≤-999 */
        OLED_ShowChinese(32, 6, CHN_异);          /* 显示"异" */
        OLED_ShowChinese(48, 6, CHN_常);          /* 显示"常" → "异常"(传感器故障) */
      } else if (temp < 8.0f) {                   /* 温度过低: 低于8°C */
        OLED_ShowChinese(32, 6, CHN_过);          /* 显示"过" */
        OLED_ShowChinese(48, 6, CHN_低);          /* 显示"低" → "过低" */
      } else {                                    /* 温度过高: 高于30°C */
        OLED_ShowChinese(32, 6, CHN_过);          /* 显示"过" */
        OLED_ShowChinese(48, 6, CHN_高);          /* 显示"高" → "过高" */
      }
      OLED_ShowString(64, 6, "        ");         /* 清空右侧剩余区域(8个空格) */
    } else if (pump_state || air_pump_state) {     /* 无温度报警, 但水泵或气泵正在运行 */
      if (pump_state && air_pump_state) {           /* 水泵+气泵同时运行 */
        OLED_ShowString(0, 6, "PUMP ON AIR ON  ");  /* 14+2空格=16字符 */
      } else if (pump_state) {                      /* 仅水泵运行 */
        OLED_ShowString(0, 6, "PUMP ON         ");
      } else {                                      /* 仅气泵运行 */
        OLED_ShowString(0, 6, "AIR ON          ");
      }
    } else {                                      /* 无温度报警 */
      OLED_ShowString(0, 6, "                ");  /* 清空第6行全部(16个空格) */
    }
  } else if (disp_mode == 2) {                    /* 显示模式2: 浊度详情 */
    /* ===== 浊度详情模式 ===== */
    OLED_ShowChinese(0, 4, CHN_浊);               /* 第4行第0列: 显示"浊" */
    OLED_ShowChinese(16, 4, CHN_度);              /* 第4行第16列: 显示"度" → "浊度" */
    OLED_ShowString(32, 4, ":");                  /* 显示冒号":" */
    OLED_ShowFloat(40, 4, turb, 1);               /* 显示浊度百分比(1位小数) */
    OLED_ShowString(96, 4, "%   ");               /* 显示百分号"%"并清空右侧 */

    if (turb_a) {                                 /* 浊度报警 */
      OLED_ShowChinese(0, 6, CHN_浊);             /* 第6行第0列: 显示"浊" */
      OLED_ShowChinese(16, 6, CHN_度);            /* 第6行第16列: 显示"度" → "浊度" */
      OLED_ShowChinese(32, 6, CHN_过);            /* 显示"过" */
      OLED_ShowChinese(48, 6, CHN_高);            /* 显示"高" → "过高" */
      OLED_ShowString(64, 6, "        ");         /* 清空右侧剩余区域 */
    } else if (pump_state || air_pump_state) {     /* 无浊度报警, 但水泵或气泵正在运行 */
      if (pump_state && air_pump_state) {
        OLED_ShowString(0, 6, "PUMP ON AIR ON  ");
      } else if (pump_state) {
        OLED_ShowString(0, 6, "PUMP ON         ");
      } else {
        OLED_ShowString(0, 6, "AIR ON          ");
      }
    } else {                                      /* 无浊度报警 */
      OLED_ShowString(0, 6, "                ");  /* 清空第6行全部 */
    }
  } else if (disp_mode == 3) {                    /* 显示模式3: pH详情 */
    /* ===== pH详情模式 ===== */
    OLED_ShowString(0, 4, "PH");                  /* 第4行第0列: 显示"PH" */
    OLED_ShowString(16, 4, ":");                  /* 显示冒号":" */
    OLED_ShowFloat(24, 4, ph, 2);                 /* 显示pH值(2位小数) */
    OLED_ShowString(56, 4, "         ");          /* 清空右侧(9个空格=72像素, 从col56到col127) */

    if (ph_a) {                                   /* pH报警 */
      OLED_ShowString(0, 6, "PH");                /* 第6行第0列: 显示"PH" */
      if (ph < 3.0f) {                            /* pH过低: 低于3.0 */
        OLED_ShowChinese(16, 6, CHN_过);          /* 显示"过" */
        OLED_ShowChinese(32, 6, CHN_低);          /* 显示"低" → "过低" */
      } else {                                    /* pH过高: 高于13.0 */
        OLED_ShowChinese(16, 6, CHN_过);          /* 显示"过" */
        OLED_ShowChinese(32, 6, CHN_高);          /* 显示"高" → "过高" */
      }
      OLED_ShowString(48, 6, "          ");       /* 清空右侧剩余区域 */
    } else if (pump_state || air_pump_state) {     /* 无pH报警, 但水泵或气泵正在运行 */
      if (pump_state && air_pump_state) {
        OLED_ShowString(0, 6, "PUMP ON AIR ON  ");
      } else if (pump_state) {
        OLED_ShowString(0, 6, "PUMP ON         ");
      } else {
        OLED_ShowString(0, 6, "AIR ON          ");
      }
    } else {                                      /* 无pH报警 */
      OLED_ShowString(0, 6, "                ");  /* 清空第6行全部 */
    }
  } else if (disp_mode == 4) {                    /* 显示模式4: 水位详情 */
    /* ===== 水位详情模式 =====
     * 第1行(页0-1): 日期 (公共区, 已显示)
     * 第2行(页2-3): 时间 (公共区, 已显示)
     * 第3行(页4-5): 实时水位高度
     * 第4行(页6-7): 报警信息 */
    OLED_ShowChinese(0, 4, CHN_水);               /* 页4-5: "水" */
    OLED_ShowChinese(16, 4, CHN_位);              /* 页4-5: "位" → "水位" */
    OLED_ShowString(32, 4, ":");                  /* 页4: ":" */
    OLED_ShowFloat(40, 4, water_level, 1);        /* 页4: 水位值(cm), 1位小数 */
    OLED_ShowString(72, 4, "cm");                 /* 页4: 单位cm */
    OLED_ShowString(88, 4, "     ");              /* 清空右侧 */

    /* 第4行(页6-7): 报警信息 / 诊断数据 */
    if (hcsr04_fault) {
      /* 传感器故障: 显示原始距离 + 下降沿捕获次数(轮询) */
      int d_int = (int)raw_distance_diag;          /* 整数部分(cm) */
      int d_dec = (int)((raw_distance_diag - d_int) * 10.0f); /* 小数部分(0.1cm) */
      if (d_dec < 0) d_dec = -d_dec;               /* 处理负数 */
      snprintf(buf, sizeof(buf), "D=%d.%d F%lu",
               d_int, d_dec, echo_falling_cnt);
      OLED_ShowString(0, 6, buf);
      OLED_ShowString(112, 6, "  ");             /* 清空右侧 */
    } else if (water_a) {
      OLED_ShowChinese(0, 6, CHN_警);             /* 页6-7: "警" */
      OLED_ShowChinese(16, 6, CHN_告);            /* 页6-7: "告" → "警告" */
      OLED_ShowString(32, 6, ":");                /* 页6: ":" */
      if (water_low) {
        OLED_ShowChinese(40, 6, CHN_水);          /* 页6-7: "水" */
        OLED_ShowChinese(56, 6, CHN_位);          /* 页6-7: "位" */
        OLED_ShowChinese(72, 6, CHN_过);          /* 页6-7: "过" */
        OLED_ShowChinese(88, 6, CHN_低);          /* 页6-7: "低" → "水位过低" */
      } else {
        OLED_ShowChinese(40, 6, CHN_水);          /* 页6-7: "水" */
        OLED_ShowChinese(56, 6, CHN_位);          /* 页6-7: "位" */
        OLED_ShowChinese(72, 6, CHN_过);          /* 页6-7: "过" */
        OLED_ShowChinese(88, 6, CHN_高);          /* 页6-7: "高" → "水位过高" */
      }
      OLED_ShowString(104, 6, "   ");             /* 清空右侧 */
    } else {
      OLED_ShowChinese(0, 6, CHN_水);             /* 页6-7: "水" */
      OLED_ShowChinese(16, 6, CHN_位);            /* 页6-7: "位" */
      OLED_ShowChinese(32, 6, CHN_正);            /* 页6-7: "正" */
      OLED_ShowChinese(48, 6, CHN_常);            /* 页6-7: "常" → "水位正常" */
      OLED_ShowString(64, 6, "        ");         /* 清空右侧 */
    }
  } else {                                        /* 显示模式0: 正常模式(显示报警信息) */
    /* ===== 正常模式 (disp_mode=0) ===== */
    /* 第4行: 显示水泵/气泵状态或留空 */
    if (pump_state || air_pump_state) {            /* 水泵或气泵正在运行 */
      if (pump_state && air_pump_state) {
        OLED_ShowString(0, 4, "PUMP ON AIR ON  ");
      } else if (pump_state) {
        OLED_ShowString(0, 4, "PUMP ON         ");
      } else {
        OLED_ShowString(0, 4, "AIR ON          ");
      }
    } else {                                       /* 两者均未运行 */
      OLED_ShowString(0, 4, "                ");       /* 清空第4行(16个空格), 避免切换模式时残留旧内容 */

    /* 第6行: 按优先级显示报警信息 */
    if (temp_a) {                                 /* 优先级1: 水温报警 */
      OLED_ShowChinese(0, 6, CHN_警);             /* 第6行第0列: 显示"警" */
      OLED_ShowChinese(16, 6, CHN_告);            /* 显示"告" → "警告" */
      OLED_ShowString(32, 6, ":");                /* 显示冒号":" */
      OLED_ShowChinese(40, 6, CHN_水);            /* 显示"水" */
      OLED_ShowChinese(56, 6, CHN_温);            /* 显示"温" → "水温" */
      OLED_ShowChinese(72, 6, CHN_异);            /* 显示"异" */
      OLED_ShowChinese(88, 6, CHN_常);            /* 显示"常" → "异常" */
      OLED_ShowString(104, 6, "   ");            /* 清空右侧(col104~127, 3空格=24像素) */
    } else if (ph_a) {                            /* 优先级2: pH报警 */
      OLED_ShowChinese(0, 6, CHN_警);             /* 显示"警" */
      OLED_ShowChinese(16, 6, CHN_告);            /* 显示"告" → "警告" */
      OLED_ShowString(32, 6, ":");                /* 显示冒号":" */
      OLED_ShowString(40, 6, "PH");               /* 显示"PH" */
      OLED_ShowChinese(56, 6, CHN_异);            /* 显示"异" */
      OLED_ShowChinese(72, 6, CHN_常);            /* 显示"常" → "异常" */
      OLED_ShowString(88, 6, "     ");            /* 清空右侧 */
    } else if (water_a) {                         /* 优先级3: 水位报警 */
      OLED_ShowChinese(0, 6, CHN_警);             /* 显示"警" */
      OLED_ShowChinese(16, 6, CHN_告);            /* 显示"告" → "警告" */
      OLED_ShowString(32, 6, ":");                /* 显示冒号":" */
      OLED_ShowChinese(40, 6, CHN_水);            /* 显示"水" */
      OLED_ShowChinese(56, 6, CHN_位);            /* 显示"位" → "水位" */
      OLED_ShowChinese(72, 6, CHN_异);            /* 显示"异" */
      OLED_ShowChinese(88, 6, CHN_常);            /* 显示"常" → "水位异常" */
      OLED_ShowString(104, 6, "   ");            /* 清空右侧(col104~127, 3空格=24像素) */
    } else if (turb_a) {                          /* 优先级4: 浊度报警 */
      OLED_ShowChinese(0, 6, CHN_警);             /* 显示"警" */
      OLED_ShowChinese(16, 6, CHN_告);            /* 显示"告" → "警告" */
      OLED_ShowString(32, 6, ":");                /* 显示冒号":" */
      OLED_ShowChinese(40, 6, CHN_浊);            /* 显示"浊" */
      OLED_ShowChinese(56, 6, CHN_度);            /* 显示"度" → "浊度" */
      OLED_ShowChinese(72, 6, CHN_异);            /* 显示"异" */
      OLED_ShowChinese(88, 6, CHN_常);            /* 显示"常" → "异常" */
      OLED_ShowString(104, 6, "   ");            /* 清空右侧(col104~127, 3空格=24像素) */
    } else {                                      /* 无任何报警 */
      OLED_ShowString(0, 6, "                ");  /* 清空第6行全部(正常模式仅有日期和时间) */
    }
  }
  }
}

/* 主函数入口: 程序从这里开始执行 */
int main(void)
{
  /* ===== 系统初始化 ===== */
  HAL_Init();                                     /* HAL库初始化: 配置Flash预取、SysTick等 */
  SystemPower_Config();                           /* 系统电源配置: 设置SMPS供电模式 */
  SystemClock_Config();                           /* 系统时钟配置: MSI→PLL→160MHz */

  /* ===== 外设初始化 ===== */
  MX_GPIO_Init();                                 /* GPIO初始化: 配置所有引脚模式(由CubeMX生成) */
  MX_ICACHE_Init();                               /* ICACHE缓存初始化: 1路直接映射，加速指令读取 */
  MX_ADC1_Init();                                 /* ADC1初始化: 12位分辨率，单次转换模式 */
  MX_I2C1_Init();                                 /* I2C1初始化: 400KHz，用于OLED通信 */
  MX_RTC_Init();                                  /* RTC实时时钟初始化: LSI时钟源，BCD格式 */
  MX_TIM3_Init();                                 /* TIM3初始化: 50Hz PWM，用于舵机控制 */

  Buzzer_Init();                                  /* 蜂鸣器初始化: 配置PB5为开漏输出 */
  Buzzer_Off();                                   /* 蜂鸣器默认关闭(低电平) */
  if (OLED_Init() != HAL_OK) { Error_Handler(); } /* OLED初始化: 发送SSD1306初始化序列，失败则停机 */
  OLED_Clear();                                   /* 清空OLED屏幕: 所有像素变黑 */

  DS18B20_Init();                                 /* DS18B20温度传感器初始化: 配置PA0开漏、复位传感器 */
  HCSR04_Init();                                  /* HC-SR04超声波初始化: 使能DWT周期计数器 */

  /* ===== 初始化传感器缓冲区: 各采集8次填满环形缓冲区 ===== */
  for (uint8_t i = 0; i < 8; i++) { buf_turb[i]  = adc_read(ADC_CHANNEL_3); }  /* 循环8次: 采集浊度(PC2→ADC1_IN3) */
  for (uint8_t i = 0; i < 8; i++) { buf_water[i] = adc_read(ADC_CHANNEL_6); }  /* 循环8次: 采集水位(PA1→ADC1_IN6) */
  for (uint8_t i = 0; i < 8; i++) { buf_ph[i]    = adc_read(ADC_CHANNEL_1); }  /* 循环8次: 采集pH(PC0→ADC1_IN1) */

  /* 启动舵机PWM输出 (TIM3_CH1 → PB4) */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);       /* 启动TIM3通道1的PWM输出 */
  SolarTracker_Init();                            /* 追光模块初始化: 舵机归中90°、配置光敏GPIO */

  /* ===== 按键GPIO初始化 ===== */
  /* 按键引脚分配: PA2=注水, PA6=消音, PB8=温度模式, PB13=浊度模式, PB14=pH模式, PB15=水位模式 */
  __HAL_RCC_GPIOA_CLK_ENABLE();                   /* 使能GPIOA时钟(PA2注水/PA6消音按键) */
  GPIO_InitTypeDef btn = {0};                     /* GPIO初始化结构体: 先全部清零 */
  btn.Mode = GPIO_MODE_INPUT;                     /* 引脚模式: 数字输入 */
  btn.Pull = GPIO_PULLUP;                         /* 上拉电阻: 未按下时读1，按下时读0(低电平有效) */
  btn.Pin = GPIO_PIN_2;                           /* 选择PA2引脚 */
  HAL_GPIO_Init(GPIOA, &btn);                     /* 初始化PA2: 注水按键 */
  btn.Pin = GPIO_PIN_3;                           /* 选择PA3引脚 */
  HAL_GPIO_Init(GPIOA, &btn);                     /* 初始化PA3: 增氧按键 */
  btn.Pin = GPIO_PIN_6;                           /* 选择PA6引脚 */
  HAL_GPIO_Init(GPIOA, &btn);                     /* 初始化PA6: 消音按键 */

  __HAL_RCC_GPIOB_CLK_ENABLE();                   /* 使能GPIOB时钟(PB8/PB13/PB14/PB15模式按键) */
  btn.Pin = GPIO_PIN_8;                           /* 选择PB8引脚 */
  HAL_GPIO_Init(GPIOB, &btn);                     /* 初始化PB8: 温度显示模式切换按键 */
  btn.Pin = GPIO_PIN_13;                          /* 选择PB13引脚 */
  HAL_GPIO_Init(GPIOB, &btn);                     /* 初始化PB13: 浊度显示模式切换按键 */
  btn.Pin = GPIO_PIN_14;                          /* 选择PB14引脚 */
  HAL_GPIO_Init(GPIOB, &btn);                     /* 初始化PB14: pH显示模式切换按键 */
  btn.Pin = GPIO_PIN_15;                          /* 选择PB15引脚 */
  HAL_GPIO_Init(GPIOB, &btn);                     /* 初始化PB15: 水位显示模式切换按键 */

  /* ===== 注水泵继电器GPIO初始化 (PB3, 开漏输出, 适配5V继电器) ===== */
  __HAL_RCC_GPIOB_CLK_ENABLE();                   /* 使能GPIOB时钟(PB3水泵继电器) */
  GPIO_InitTypeDef pump_gpio = {0};               /* GPIO初始化结构体: 先全部清零 */
  pump_gpio.Pin = GPIO_PIN_3;                     /* 引脚: PB3 */
  pump_gpio.Mode = GPIO_MODE_OUTPUT_OD;           /* 开漏输出: 适配5V继电器(Hi-Z时由继电器模块上拉至5V) */
  pump_gpio.Pull = GPIO_NOPULL;                   /* 无上下拉 */
  pump_gpio.Speed = GPIO_SPEED_FREQ_LOW;          /* 低速: 继电器切换是ms级 */
  HAL_GPIO_Init(GPIOB, &pump_gpio);               /* 初始化PB3为开漏输出 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);  /* 默认关闭水泵(Hi-Z, 继电器模块上拉至5V=关) */

  /* ===== 增氧气泵继电器GPIO初始化 (PB10, 开漏输出, 适配5V继电器) ===== */
  __HAL_RCC_GPIOB_CLK_ENABLE();                   /* 使能GPIOB时钟(PB10增氧气泵继电器) */
  pump_gpio.Pin = GPIO_PIN_10;                    /* 引脚: PB10 */
  HAL_GPIO_Init(GPIOB, &pump_gpio);               /* 初始化PB10为开漏输出(复用pump_gpio配置) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);  /* 默认关闭气泵(Hi-Z, 继电器模块上拉至5V=关) */

  /* ===== 板载外设初始化 ===== */
  BSP_LED_Init(LED_GREEN);                        /* 初始化NUCLEO板载绿色LED(LD1) */
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_GPIO);      /* 初始化用户按键B1(PC13), GPIO轮询模式(不用EXTI, 避免中断冲突) */
  BspCOMInit.BaudRate = 115200;                   /* 串口波特率: 115200 bps */
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;      /* 串口数据位: 8位 */
  BspCOMInit.StopBits = COM_STOPBITS_1;           /* 串口停止位: 1位 */
  BspCOMInit.Parity = COM_PARITY_NONE;            /* 串口校验位: 无校验 */
  BspCOMInit.HwFlowCtl = COM_HWCONTROL_NONE;      /* 串口硬件流控: 无(RTS/CTS不使用) */
  BSP_COM_Init(COM1, &BspCOMInit);                /* 初始化串口1: TX=PA9, RX=PA10 */

  /* ===== 主循环变量 ===== */
  uint32_t led_tick = 0, ds18b20_tick = 0, hcsr04_tick = 0;  /* LED闪烁时间戳, DS18B20转换时间戳, HC-SR04触发时间戳 */
  uint32_t emi_protection_until = 0;                       /* EMI保护窗口结束时间戳(ms): 继电器动作后500ms内跳过传感器/I2C操作 */
  uint8_t  emi_recovery_needed = 0;                        /* EMI恢复标志: 1=EMI窗口结束后需重新初始化I2C总线 */
  uint8_t  emi_recovery_retry = 0;                         /* I2C恢复重试计数: 最多重试3次, 防止反复恢复占用CPU */
  uint32_t emi_recovery_tick = 0;                          /* 上次I2C恢复尝试时间戳(ms): 用于定期重置恢复计数 */
  uint32_t relay_last_switch = 0;                          /* 上次继电器动作时间戳(ms): 最小间隔2000ms, 防止快速切换导致卡死 */
  uint8_t  ds18b20_state = 0;                      /* DS18B20状态机: 0=空闲等待, 1=温度转换中 */
  uint8_t  ds18b20_fail = 0;                       /* DS18B20连续失败计数: 连续5次失败后重新初始化传感器 */
  uint8_t  muted = 0, mute_prev = 1;               /* muted: 消音状态(1=已消音), mute_prev: 消音按键上次状态 */
  uint32_t mute_debounce = 0;                      /* 消音按键防抖时间戳 */
  uint8_t  disp_mode = 0;                          /* 当前显示模式: 0=正常, 1=温度, 2=浊度, 3=pH, 4=水位 */
  uint8_t  temp_prev = 1, turb_prev = 1, ph_prev = 1, water_prev = 1; /* 各模式按键上次状态: 1=未按下(上拉) */
  uint32_t temp_debounce = 0, turb_debounce = 0, ph_debounce = 0, water_debounce = 0; /* 按键防抖时间戳 */
  uint8_t  need_redraw = 1;                         /* OLED刷新标志: 1=需要刷新, 0=无需刷新 */
  uint8_t  last_sec = 0xFF;                         /* 上次显示的秒数(初始值0xFF确保首次强制刷新) */
  uint8_t  pump_manual = 0, pump_state = 0;         /* pump_manual: 手动注水模式(1=手动), pump_state: 水泵当前状态(1=开启) */
  uint8_t  fill_prev = 1;                           /* 注水按键上次状态: 1=未按下(上拉) */
  uint8_t  air_pump_manual = 0, air_pump_state = 0; /* air_pump_manual: 手动增氧模式(1=手动), air_pump_state: 气泵当前状态(1=开启) */
  uint8_t  air_prev = 1;                            /* 增氧按键上次状态: 1=未按下(上拉) */
  float    water_level_filtered = 0.0f;             /* 水位低通滤波值(米): 减少测量噪声 */
  uint8_t  water_level_filter_init = 0;            /* 滤波初始化标志: 0=未初始化(首次有效数据直接赋值), 1=已初始化 */
  uint8_t  water_low_display = 0;                   /* 水位过低显示标志(施密特触发器防抖后): 1=过低, 0=正常 */
  float    sim_water_level = 0.0f;                  /* 模拟水位值(cm): 蓝色用户按键B1按下递增, 仅在disp_mode=4时启用 */
  uint8_t  user_btn_prev = 1;                       /* 蓝色用户按键(B1)上次状态: 1=未按下 */
  uint32_t user_btn_debounce = 0;                   /* 蓝色用户按键(B1)防抖时间戳 */
  uint8_t  hcsr04_fault = 0;                        /* HC-SR04故障标志: 1=传感器故障(连续无效), 0=正常 */
  uint32_t i2c_health_tick = 0;                     /* I2C健康检查时间戳(ms): 每5秒检查一次I2C总线是否正常 */
  uint32_t heartbeat = 0;                           /* 主循环心跳计数器: 每次循环递增, 用于检测死锁 */

  /* ===== 主循环 ===== */
  while (1)                                         /* 无限循环: 持续执行传感器采集和显示更新 */
  {
    uint32_t now = HAL_GetTick();                   /* 获取当前系统时间戳(ms)，所有定时基于此值 */
    uint8_t emi_active = (now < emi_protection_until); /* EMI保护窗口激活标志: 继电器动作后500ms内为1 */

    /* 报警标志变量: 声明在if(!emi_active)之外, 供OLED刷新使用(EMI窗口内保留上次值) */
    uint32_t ta = 0, wa = 0, pa = 0;               /* 浊度/水位/pH ADC平均值(EMI窗口内使用上次值) */
    uint8_t  temp_a = 0, ph_a = 0, turb_a = 0;     /* 水温/pH/浊度报警标志 */
    uint8_t  water_low = 0, water_high = 0, water_a = 0; /* 水位过低/过高/综合报警标志 */
    uint8_t  water_high_hcsr04 = 0;                       /* HC-SR04水位过高报警标志(0.5cm滞回防抖) */

    /* --- EMI保护: 继电器动作后500ms内跳过所有传感器/I2C/ADC操作, 防止电磁干扰导致总线锁死 --- */
    if (!emi_active) {
      /* --- 定期重置恢复计数: 每5秒允许重新尝试I2C恢复, 防止永久放弃 --- */
      if (emi_recovery_retry >= 3 && now - emi_recovery_tick > 5000) {
        emi_recovery_retry = 0;                           /* 超过5秒, 重置计数, 允许再次尝试恢复 */
      }
      /* --- I2C总线恢复: EMI窗口刚结束或恢复失败时重试(最多3次) --- */
      if (emi_recovery_needed && emi_recovery_retry < 3) {
        emi_recovery_needed = 0;                         /* 清除恢复标志 */
        emi_recovery_retry++;                            /* 累加重试计数 */
        emi_recovery_tick = now;                         /* 记录本次恢复尝试时间戳 */
        /* Step1: 手动恢复I2C总线: 将SCL/SDA切换为GPIO, 发送9个时钟脉冲释放被锁死的从设备 */
        GPIO_InitTypeDef g = {0};                        /* GPIO初始化结构体 */
        g.Pin = GPIO_PIN_6 | GPIO_PIN_7;                 /* PB6=SCL, PB7=SDA */
        g.Mode = GPIO_MODE_OUTPUT_OD;                    /* 开漏输出(兼容I2C总线) */
        g.Pull = GPIO_NOPULL;                            /* 无上下拉(外部已有上拉电阻) */
        g.Speed = GPIO_SPEED_FREQ_LOW;                   /* 低速(手动翻转无需高速) */
        HAL_GPIO_Init(GPIOB, &g);                        /* 将PB6/PB7切换为GPIO模式 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET); /* SDA释放为高 */
        for (uint8_t i = 0; i < 9; i++) {                /* 发送9个SCL时钟脉冲 */
          HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);  /* SCL高 */
          HAL_Delay(1);                                  /* 等待1ms(低速恢复) */
          HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); /* SCL低 */
          HAL_Delay(1);                                  /* 等待1ms */
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);  /* SCL恢复高电平 */
        /* Step2: 硬件复位I2C1外设(仅恢复总线不够, 外设寄存器可能已卡死) */
        HAL_I2C_DeInit(&hi2c1);                           /* 反初始化I2C1(清除HAL状态+关闭时钟) */
        __HAL_RCC_I2C1_FORCE_RESET();                     /* 置位I2C1复位(寄存器全部清零) */
        for (volatile uint32_t d = 0; d < 100; d++) { __NOP(); } /* 等待复位生效(约100个CPU周期) */
        __HAL_RCC_I2C1_RELEASE_RESET();                   /* 释放I2C1复位 */
        MX_I2C1_Init();                                   /* 重新初始化I2C1(配置时钟/GPIO/时序) */
        HAL_Delay(10);                                    /* 等待I2C和OLED稳定(10ms) */
        /* Step3: 验证I2C总线是否恢复, 失败则标记下次重试 */
        if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_I2C_ADDR, 3, 10) != HAL_OK) {
          emi_recovery_needed = 1;                        /* 恢复失败: 标记下次循环重试 */
        } else {
          emi_recovery_retry = 0;                         /* 恢复成功: 清零重试计数 */
        }
      }
    buf_turb[idx]  = adc_read(ADC_CHANNEL_3);       /* 采集浊度: PC2 → ADC1_IN3，存入环形缓冲 */
    buf_water[idx] = adc_read(ADC_CHANNEL_6);       /* 采集水位: PA1 → ADC1_IN6，存入环形缓冲 */
    buf_ph[idx]    = adc_read(ADC_CHANNEL_1);       /* 采集pH:   PC0 → ADC1_IN1，存入环形缓冲 */
    idx = (idx + 1) & 7;                            /* 环形缓冲索引+1: 位与7实现0~7循环(idx=7→0) */

    /* --- 计算8次采样的平均值(滑动平均滤波) --- */
    ta = 0; wa = 0; pa = 0;                         /* 浊度累加器, 水位累加器, pH累加器(重新赋值) */
    for (uint8_t i = 0; i < 8; i++) {               /* 遍历8个缓冲区元素 */
      ta += buf_turb[i];                            /* 累加浊度值 */
      wa += buf_water[i];                           /* 累加水位值 */
      pa += buf_ph[i];                              /* 累加pH值 */
    }
    ta >>= 3;                                       /* 浊度累加右移3位=除以8(求平均值) */
    wa >>= 3;                                       /* 水位累加右移3位=除以8(求平均值) */
    pa >>= 3;                                       /* pH累加右移3位=除以8(求平均值) */

    /* --- 浊度百分比计算 --- */
    {
      float p = 100.0f - (float)ta / 4095.0f * 100.0f; /* ADC值→浊度%: ADC越小→浊度越高(0%清, 100%浊) */
      if (p < 0.0f) p = 0.0f;                           /* 下限保护: 浊度不低于0% */
      turb_pct = p;                                      /* 更新全局浊度百分比变量 */
    }

    /* --- pH值计算 --- */
    {
      float ph = 7.0f;                                /* 默认pH值: 中性7.0 */
      if (pa > 100 && pa < 3995) {                    /* ADC值有效范围检查: 排除开路(0)和短路(4095) */
        float v = (float)pa / 4095.0f * 3.3f;         /* ADC值→电压: 12位ADC, 参考电压3.3V */
        ph = 7.0f + (2.5f - v) / 0.18f;               /* 电压→pH: PH-4502C公式，中性点2.5V, 斜率0.18V/pH */
        if (ph < 0.0f) ph = 0.0f;                     /* 下限保护: pH不低于0 */
        if (ph > 14.0f) ph = 14.0f;                   /* 上限保护: pH不超过14 */
      }
      ph_value = ph;                                  /* 更新全局pH值变量 */
    }

    /* --- DS18B20非阻塞水温读取 (状态机模式，不会阻塞主循环) --- */
    if (ds18b20_state == 0 && now - ds18b20_tick >= 2500) { /* 状态空闲 且 距上次转换≥2.5秒 */
      DS18B20_StartConversion();                      /* 启动DS18B20温度转换(发送0x44命令) */
      ds18b20_state = 1;                              /* 状态切换: 0→1(转换中) */
      ds18b20_tick = now;                             /* 记录转换启动时间戳 */
    }
    if (ds18b20_state == 1 && DS18B20_IsConversionDone()) { /* 状态转换中 且 转换已完成 */
      float t = DS18B20_ReadResult();                 /* 读取DS18B20温度结果(°C) */
      if (t > -900.0f) {
        temperature = t;                              /* 有效温度(>-900°C)则更新全局变量 */
        ds18b20_fail = 0;                             /* 成功读取: 清零失败计数 */
      } else {
        ds18b20_fail++;                               /* 读取失败: 累加失败计数 */
        /* 连续5次失败后尝试重新初始化DS18B20传感器恢复通信 */
        if (ds18b20_fail >= 5) {
          DS18B20_Init();                             /* 重新初始化OneWire引脚和DWT */
          HCSR04_ReinitEXTI();                        /* 恢复EXTI0配置: DS18B20_Init可能清除EXTI0寄存器 */
          ds18b20_fail = 0;                           /* 重置失败计数, 继续尝试 */
        }
      }
      ds18b20_state = 0;                              /* 状态切换: 1→0(空闲，等待下次触发) */
    } else if (ds18b20_state == 1 && now - ds18b20_tick > 2000) { /* 超时2秒: 转换启动失败(传感器不存在/复位失败) */
      ds18b20_state = 0;                              /* 复位状态机, 等待下次触发 */
    }

    /* --- 报警条件判断(水温/pH/浊度/水位) --- */
    temp_a  = (temperature <= -999.0f || temperature < temp_alarm_low_edit || temperature > temp_alarm_high_edit); /* 水温报警: 故障/过低/过高 */
    ph_a    = (ph_value < ph_safe_low_edit || ph_value > ph_safe_high_edit);            /* pH报警: 低于安全下限或高于安全上限 */
    turb_a  = (ta < 820);                                        /* 浊度报警: ADC平均值<820(水质浑浊) */

    /* Water Sensor接触式水位过高施密特触发器防抖: ±200 ADC滞回, 防止ADC在阈值附近波动导致"警"闪烁 */
    static uint8_t water_high_stable = 0;                                  /* 防抖后的水位过高标志(静态变量, 跨调用保持) */
    if (wa > WATER_SENSOR_HIGH_ADC + 200) {                                /* ADC > 2700 → 确认水位过高 */
      water_high_stable = 1;
    } else if (wa < WATER_SENSOR_HIGH_ADC - 200) {                         /* ADC < 2300 → 确认水位正常 */
      water_high_stable = 0;
    }
    /* 在2300~2700之间保持上一状态, 不翻转 */
    water_high = water_high_stable;                                /* Water Sensor水位过高(防抖后) */
    }  /* end of if (!emi_active) — EMI保护窗口结束: 传感器读数完成 */

    /* --- HC-SR04超声波水位测量(每200ms触发一次, 全轮询阻塞式, 不受BASEPRI中断屏蔽影响) --- */
    if (now - hcsr04_tick >= 200) {                  /* 距上次触发≥200ms */
      hcsr04_tick = now;                             /* 更新触发时间戳 */

      /* 全轮询阻塞式测距: 触发脉冲后立即轮询Echo两沿, 不依赖中断, 精度=中断方案 */
      float dist_cm = HCSR04_MeasureBlocking(temperature); /* 返回距离(cm), -1=无效 */

      if (dist_cm >= 0.0f) {                         /* 有效距离: 转换为水位并滤波 */
        /* 水位(cm) = 容器高度(cm) + 传感器偏移(cm) - 超声波距离(cm) */
        float ch = container_height_cm;
        if (ch < 1.0f) ch = DEFAULT_CONTAINER_HEIGHT_CM;
        float effective_height = ch + (SENSOR_OFFSET_M * 100.0f);
        float wl = effective_height - dist_cm;
        if (wl < 0.0f)             wl = 0.0f;
        if (wl > effective_height) wl = effective_height;

        hcsr04_fail_count = 0;                       /* 有效数据, 清零故障计数 */
        hcsr04_fault = 0;                            /* 有效数据, 清除故障标志 */
        /* 一阶低通滤波: 首次有效数据直接赋值, 后续使用 filtered = filtered * 0.3 + new * 0.7 */
        if (!water_level_filter_init) {
          water_level_filtered = wl;                 /* 首次有效数据, 直接赋值避免从0缓慢收敛 */
          water_level_filter_init = 1;               /* 标记已初始化 */
        } else {
          water_level_filtered = water_level_filtered * 0.3f + wl * 0.7f;
        }
        water_level_cm = water_level_filtered; /* 更新显示用的水位值(cm) */

        /* 施密特触发器滞回防抖: 0.5cm滞回区间, 防止水位在阈值附近波动导致"警"字闪烁 */
        static uint8_t water_low_stable = 0;              /* 经防抖后的水位过低标志(静态变量, 跨调用保持) */
        static uint8_t water_high_stable = 0;              /* 经防抖后的水位过高标志(HC-SR04, 静态变量) */
        if (water_level_cm < water_level_low_edit - 0.5f) {  /* 水位低于阈值-0.5cm → 确认过低 */
          water_low_stable = 1;
        } else if (water_level_cm > water_level_low_edit + 0.5f) {  /* 水位高于阈值+0.5cm → 确认正常 */
          water_low_stable = 0;
        }
        /* 在阈值±0.5cm之间保持上一状态, 不翻转 */
        if (water_level_cm > water_level_high_edit + 0.5f) {  /* 水位高于高阈值+0.5cm → 确认过高 */
          water_high_stable = 1;
        } else if (water_level_cm < water_level_high_edit - 0.5f) {  /* 水位低于高阈值-0.5cm → 确认正常 */
          water_high_stable = 0;
        }
        /* 在阈值±0.5cm之间保持上一状态, 不翻转 */
        water_low_display = water_low_stable;             /* 更新显示用的防抖标志 */
        water_high_hcsr04 = water_high_stable;             /* HC-SR04水位过高(防抖后) */
      } else {
        /* 无效数据: 累加故障计数, 连续25次(5秒)后判定HC-SR04故障 */
        if (hcsr04_fail_count < 255) hcsr04_fail_count++;
        if (hcsr04_fail_count >= 25) hcsr04_fault = 1;
      }
      /* 无效数据(wl<0)时保留上次有效值, 不更新water_level_cm */
    }

    /* --- 综合报警判断(水位部分基于HC-SR04实时数据) --- */
    water_low  = water_low_display;                                /* HC-SR04水位过低(防抖后) */
    /* water_high: 接触式传感器 或 HC-SR04水位过高, 任一触发即报警 */
    water_a = (water_low || water_high || water_high_hcsr04);     /* 综合水位报警: 过低或过高 */

    /* HC-SR04故障时使用Water Sensor接触式模块作为水位参照:
     * 当HC-SR04连续无效(故障)且Water Sensor检测到水, 说明水位正常, 清除"水位过低"报警 */
    if (hcsr04_fault && water_high) {
      water_low = 0;                                             /* 水位过低报警清除(以Water Sensor为准) */
    }

    /* --- 消音按键处理 (PA6，低电平有效, 50ms防抖) --- */
    {
      uint8_t b = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);  /* 读取PA6按键当前状态: 0=按下, 1=释放 */
      if (mute_prev == 1 && b == 0 && (now - mute_debounce) > 50) {  /* 下降沿 + 50ms防抖 */
        mute_debounce = now;                               /* 记录防抖时间戳 */
        muted = 1;                                         /* 触发消音 */
      }
      mute_prev = b;                                     /* 保存本次按键状态，供下次比较 */
    }
    /* 蜂鸣器触发: 只对实际危险条件报警, 传感器故障(温度=-999)不触发蜂鸣器 */
    uint8_t buzzer_alert = (temperature < 8.0f || temperature > 30.0f) || ph_a || turb_a || water_a;
    if (buzzer_alert) {                                /* 实际危险条件满足 */
      if (!muted) Buzzer_On();                           /* 未消音: 蜂鸣器开启报警 */
      else Buzzer_Off();                                 /* 已消音: 蜂鸣器关闭 */
    } else {                                             /* 所有报警条件都不满足 */
      Buzzer_Off();                                      /* 关闭蜂鸣器 */
      muted = 0;                                         /* 重置消音状态(报警解除后自动恢复) */
    }

    /* --- 注水按键 (PA2): 按一下切换水泵启停(最小间隔2000ms防卡死) --- */
    {
      uint8_t b = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2);  /* 读取PA2按键当前状态 */
      if (fill_prev == 1 && b == 0) {                    /* 下降沿检测: 按键按下 */
        if (now - relay_last_switch >= 2000) {           /* 继电器最小间隔2000ms: 防止快速切换导致卡死 */
          relay_last_switch = now;                       /* 更新继电器动作时间戳 */
          if (pump_state) {                                /* 水泵正在运行 → 停止 */
            pump_state = 0;                                /* 关闭水泵 */
            need_redraw = 1;                                 /* 立即刷新OLED显示状态变化 */
            pump_manual = 1;                               /* 切换到手动模式, 防止自动控制重新启动 */
            emi_protection_until = now + 500;               /* 500ms EMI保护窗口: 跳过所有传感器/I2C操作 */
            emi_recovery_needed = 1;                        /* 标记EMI窗口结束后需要I2C总线恢复 */
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);    /* 开漏Hi-Z → 继电器模块上拉至5V → 关 */
          } else {                                         /* 水泵未运行 → 手动启动注水 */
            pump_state = 1;                                  /* 手动开启水泵 */
            need_redraw = 1;                                 /* 立即刷新OLED显示状态变化 */
            pump_manual = 1;                               /* 切换到手动模式, 防止自动控制停止 */
            emi_protection_until = now + 500;               /* 500ms EMI保护窗口: 跳过所有传感器/I2C操作 */
            emi_recovery_needed = 1;                        /* 标记EMI窗口结束后需要I2C总线恢复 */
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);  /* 开漏拉低至0V → 继电器导通 → 开始注水 */
          }
          need_redraw = 1;                                 /* 触发OLED刷新: 显示注水状态变化 */
        }
      }
      fill_prev = b;                                     /* 保存本次按键状态 */
    }

    /* --- 增氧按键 (PA3): 按一下切换气泵启停(最小间隔2000ms防卡死) --- */
    {
      uint8_t b = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3);  /* 读取PA3按键当前状态 */
      if (air_prev == 1 && b == 0) {                     /* 下降沿检测: 按键按下 */
        if (now - relay_last_switch >= 2000) {           /* 继电器最小间隔2000ms: 防止快速切换导致卡死 */
          relay_last_switch = now;                       /* 更新继电器动作时间戳 */
          if (air_pump_state) {                             /* 气泵正在运行 → 停止 */
            air_pump_state = 0;                             /* 关闭气泵 */
            air_pump_manual = 1;                            /* 切换到手动模式 */
            emi_protection_until = now + 500;              /* 500ms EMI保护窗口 */
            emi_recovery_needed = 1;                        /* 标记EMI窗口结束后需要I2C总线恢复 */
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);  /* 开漏Hi-Z → 继电器断开 → 关 */
          } else {                                          /* 气泵未运行 → 手动启动增氧 */
            air_pump_state = 1;                              /* 手动开启气泵 */
            air_pump_manual = 1;                             /* 切换到手动模式 */
            emi_protection_until = now + 500;              /* 500ms EMI保护窗口 */
            emi_recovery_needed = 1;                        /* 标记EMI窗口结束后需要I2C总线恢复 */
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET); /* 开漏拉低至0V → 继电器导通 → 开始增氧 */
          }
          need_redraw = 1;                                  /* 触发OLED刷新: 显示增氧状态变化 */
        }
      }
      air_prev = b;                                       /* 保存本次按键状态 */
    }

    /* --- 注水泵自动控制逻辑(最小间隔2000ms防卡死) --- */
    if (!pump_manual) {                                  /* 自动模式(非手动) */
      if (water_low && !water_high && !water_high_hcsr04 && !pump_state && now - relay_last_switch >= 2000) {  /* 水位过低 且 未到最高 且 泵未开启 且 间隔≥2000ms → 自动注水 */
        relay_last_switch = now;                         /* 更新继电器动作时间戳 */
        pump_state = 1;                                  /* 开启水泵 */
        need_redraw = 1;                                  /* 触发OLED刷新: 更新注水状态 */
        emi_protection_until = now + 500;               /* 500ms EMI保护窗口: 跳过所有传感器/I2C操作 */
        emi_recovery_needed = 1;                        /* 标记EMI窗口结束后需要I2C总线恢复 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);  /* 开漏拉低至0V → 继电器导通 → 开始注水 */
      }
      if ((water_high || water_high_hcsr04) && pump_state && now - relay_last_switch >= 2000) {  /* 水位过高(接触式或HC-SR04) 且 泵正在运行 且 间隔≥2000ms → 停止注水 */
        relay_last_switch = now;                         /* 更新继电器动作时间戳 */
        pump_state = 0;                                  /* 关闭水泵 */
        emi_protection_until = now + 500;               /* 500ms EMI保护窗口: 跳过所有传感器/I2C操作 */
        emi_recovery_needed = 1;                        /* 标记EMI窗口结束后需要I2C总线恢复 */
        need_redraw = 1;                                  /* 触发OLED刷新: 更新注水状态 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);    /* 开漏Hi-Z → 继电器模块上拉至5V → 停止注水 */
      }
    } else {                                             /* 手动模式: 最高水位安全保护始终生效 */
      if ((water_high || water_high_hcsr04) && pump_state && now - relay_last_switch >= 2000) {  /* 水位过高(接触式或HC-SR04) 且 泵正在运行 且 间隔≥2000ms → 强制停止注水 */
        relay_last_switch = now;                         /* 更新继电器动作时间戳 */
        pump_state = 0;                                  /* 关闭水泵 */
        pump_manual = 0;                                 /* 退出手动模式, 回到自动模式 */
        emi_protection_until = now + 500;               /* 500ms EMI保护窗口: 跳过所有传感器/I2C操作 */
        emi_recovery_needed = 1;                        /* 标记EMI窗口结束后需要I2C总线恢复 */
        need_redraw = 1;                                  /* 触发OLED刷新: 更新注水状态 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);    /* 开漏Hi-Z → 继电器模块上拉至5V → 停止注水 */
      }
    }

    /* --- 增氧气泵自动控制逻辑(最小间隔2000ms防卡死) --- */
    /* 自动触发条件: 水温>28°C(高温导致溶氧降低) 或 浊度>阈值(水质变差需增氧) */
    if (!air_pump_manual) {                              /* 自动模式(非手动) */
      uint8_t need_air = (temperature > 28.0f && temperature < 999.0f)  /* 水温偏高: 溶氧降低 */
                      || (turb_pct > turb_threshold_edit);              /* 浊度过高: 水质变差 */
      if (need_air && !air_pump_state && now - relay_last_switch >= 2000) {  /* 需增氧 且 气泵未开启 且 间隔≥2000ms → 自动增氧 */
        relay_last_switch = now;                         /* 更新继电器动作时间戳 */
        air_pump_state = 1;                              /* 开启气泵 */
        need_redraw = 1;                                 /* 触发OLED刷新 */
        emi_protection_until = now + 500;               /* 500ms EMI保护窗口 */
        emi_recovery_needed = 1;                         /* 标记I2C总线恢复 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET); /* 开漏拉低→继电器导通→开始增氧 */
      }
      if (!need_air && air_pump_state && now - relay_last_switch >= 2000) {  /* 条件解除 且 气泵在运行 且 间隔≥2000ms → 停止增氧 */
        relay_last_switch = now;                         /* 更新继电器动作时间戳 */
        air_pump_state = 0;                              /* 关闭气泵 */
        need_redraw = 1;                                 /* 触发OLED刷新 */
        emi_protection_until = now + 500;               /* 500ms EMI保护窗口 */
        emi_recovery_needed = 1;                         /* 标记I2C总线恢复 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);   /* 开漏Hi-Z→继电器断开→停止增氧 */
      }
    } else {                                             /* 手动模式: 最高水位安全保护始终生效 */
      if ((water_high || water_high_hcsr04) && air_pump_state && now - relay_last_switch >= 2000) {  /* 水位过高(接触式或HC-SR04) 且 气泵在运行 且 间隔≥2000ms → 强制停止增氧 */
        relay_last_switch = now;                         /* 更新继电器动作时间戳 */
        air_pump_state = 0;                              /* 关闭气泵 */
        air_pump_manual = 0;                             /* 退出手动模式, 回到自动模式 */
        emi_protection_until = now + 500;               /* 500ms EMI保护窗口 */
        emi_recovery_needed = 1;                         /* 标记I2C总线恢复 */
        need_redraw = 1;                                 /* 触发OLED刷新 */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);   /* 开漏Hi-Z→继电器断开→停止增氧 */
      }
    }

    /* --- 主循环心跳: 每次循环递增, 防止死锁(若主循环卡死, 看门狗复位) --- */
    heartbeat++;

    /* --- I2C总线定期健康检查: 每5秒检测一次, 若总线锁死则尝试恢复(防止非EMI场景的I2C卡死) --- */
    if (now - i2c_health_tick >= 5000) {             /* 距上次检查≥5秒 */
      i2c_health_tick = now;                         /* 更新检查时间戳 */
      if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_I2C_ADDR, 1, 5) != HAL_OK) {
        /* I2C总线无响应: 标记需要恢复(复用EMI恢复机制) */
        emi_recovery_needed = 1;
        emi_recovery_retry = 0;                      /* 重置重试计数, 允许立即恢复 */
      }
    }

    /* --- 温度模式按键 (PB8): 切换显示模式 0↔1, 50ms防抖 --- */
    {
      uint8_t b = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);  /* 读取PB8按键当前状态 */
      if (temp_prev == 1 && b == 0 && (now - temp_debounce) > 50) {  /* 下降沿 + 50ms防抖 */
        temp_debounce = now;                               /* 记录防抖时间戳 */
        edit_active = 0;                                   /* 退出编辑模式 */
        edit_target = EDIT_NONE;                           /* 清除编辑目标 */
        edit_cursor = 0;                                   /* 重置光标 */
        Keypad_Reset();                                    /* 清除键盘消抖状态 */
        disp_mode = (disp_mode == 1) ? 0 : 1;            /* 切换模式: 当前是1→改为0, 否则→改为1 */
        need_redraw = 1;                                 /* 设置刷新标志: 触发OLED重绘 */
      }
      temp_prev = b;                                     /* 保存本次按键状态 */
    }

    /* --- 浊度模式按键 (PB13): 切换显示模式 0↔2, 50ms防抖 --- */
    {
      uint8_t b = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13); /* 读取PB13按键当前状态 */
      if (turb_prev == 1 && b == 0 && (now - turb_debounce) > 50) {  /* 下降沿 + 50ms防抖 */
        turb_debounce = now;                               /* 记录防抖时间戳 */
        edit_active = 0;                                   /* 退出编辑模式 */
        edit_target = EDIT_NONE;                           /* 清除编辑目标 */
        edit_cursor = 0;                                   /* 重置光标 */
        Keypad_Reset();                                    /* 清除键盘消抖状态 */
        disp_mode = (disp_mode == 2) ? 0 : 2;            /* 切换模式: 当前是2→改为0, 否则→改为2 */
        need_redraw = 1;                                 /* 设置刷新标志 */
      }
      turb_prev = b;                                     /* 保存本次按键状态 */
    }

    /* --- pH模式按键 (PB14): 切换显示模式 0↔3, 50ms防抖 --- */
    {
      uint8_t b = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14); /* 读取PB14按键当前状态 */
      if (ph_prev == 1 && b == 0 && (now - ph_debounce) > 50) {  /* 下降沿 + 50ms防抖 */
        ph_debounce = now;                                 /* 记录防抖时间戳 */
        edit_active = 0;                                   /* 退出编辑模式 */
        edit_target = EDIT_NONE;                           /* 清除编辑目标 */
        edit_cursor = 0;                                   /* 重置光标 */
        Keypad_Reset();                                    /* 清除键盘消抖状态 */
        disp_mode = (disp_mode == 3) ? 0 : 3;            /* 切换模式: 当前是3→改为0, 否则→改为3 */
        need_redraw = 1;                                 /* 设置刷新标志 */
      }
      ph_prev = b;                                       /* 保存本次按键状态 */
    }

    /* --- 水位模式按键 (PB15): 切换显示模式 0↔4, 50ms防抖 --- */
    {
      uint8_t b = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15); /* 读取PB15按键当前状态 */
      if (water_prev == 1 && b == 0 && (now - water_debounce) > 50) {  /* 下降沿 + 50ms防抖 */
        water_debounce = now;                              /* 记录防抖时间戳 */
        edit_active = 0;                                   /* 退出编辑模式 */
        edit_target = EDIT_NONE;                           /* 清除编辑目标 */
        edit_cursor = 0;                                   /* 重置光标 */
        Keypad_Reset();                                    /* 清除键盘消抖状态 */
        disp_mode = (disp_mode == 4) ? 0 : 4;            /* 切换模式: 当前是4→改为0, 否则→改为4 */
        if (disp_mode == 4) {                          /* 进入水位模式: 模拟水位从0开始 */
          sim_water_level = 0.0f;
        }
        need_redraw = 1;                                 /* 设置刷新标志 */
      }
      water_prev = b;                                    /* 保存本次按键状态 */
    }

    /* --- 蓝色用户按键 (B1, PC13): 水位模式下递增模拟水位 + 舵机左右切换, 50ms防抖 --- */
    {
      static uint8_t servo_side = 0;                     /* 舵机切换标志: 0=左边(0°), 1=右边(180°) */
      uint8_t b = (uint8_t)BSP_PB_GetState(BUTTON_USER); /* 读取B1按键: 0=按下(GPIO_PIN_RESET), 1=释放 */
      if (user_btn_prev == 1 && b == 0 && (now - user_btn_debounce) > 50) {  /* 下降沿 + 50ms防抖 */
        user_btn_debounce = now;                          /* 记录防抖时间戳 */
        if (disp_mode == 4) {                             /* 水位模式: 递增模拟水位 */
          sim_water_level += 0.5f;                        /* 每次按下水位递增0.5cm */
          if (sim_water_level > 8.5f) {                   /* 超过容器高度8.5cm */
            sim_water_level = 0.0f;                       /* 归零重新开始 */
          }
          need_redraw = 1;                                /* 触发OLED刷新 */
        }
        /* 舵机左右切换(与水位任务同时进行) */
        servo_side = !servo_side;                         /* 翻转切换标志 */
        SolarTracker_SetManualAngle(servo_side ? 180 : 0); /* 0°→180° 或 180°→0° */
      }
      user_btn_prev = b;                                  /* 保存本次按键状态 */
    }

    /* --- 编辑模式按键 (PC7): 进入/退出编辑模式, 50ms防抖 --- */
    {
      static uint8_t edit_prev = 1;                     /* 编辑按键上次状态: 1=未按下(上拉) */
      static uint32_t edit_debounce = 0;                 /* 编辑按键防抖时间戳 */
      uint8_t b = HAL_GPIO_ReadPin(EDIT_BUTTON_GPIO_Port, EDIT_BUTTON_Pin);
      if (edit_prev == 1 && b == 0 && (now - edit_debounce) > 50) {  /* 下降沿 + 50ms防抖 */
        edit_debounce = now;                              /* 记录防抖时间戳 */
        if (edit_active) {
          /* 已在编辑模式: 退出编辑模式并返回寻常模式(放弃修改) */
          edit_active = 0;
          edit_target = EDIT_NONE;
          edit_cursor = 0;
          disp_mode = 0;                                 /* 退出编辑时返回寻常模式 */
          Keypad_Reset();                                /* 清除消抖状态 */
        } else {
          /* 未在编辑模式: 进入编辑模式 */
          EditTarget_t t = EditParam_GetTargetByMode(disp_mode);
          if (t != EDIT_NONE) {
            EditParam_Enter(t);
          }
        }
        need_redraw = 1;
      }
      edit_prev = b;
    }

    /* --- 矩阵键盘扫描: 编辑模式下处理按键输入 --- */
    if (edit_active) {
      uint8_t key = Keypad_Scan();
      if (EditParam_ProcessKey(key)) {
        need_redraw = 1;                                 /* 按键修改了数据, 触发刷新 */
      }
      HAL_Delay(8);                                      /* 8ms延迟, 确保消抖间隔≥10ms(含扫描耗时) */
    }

    /* --- 编辑模式闪烁定时器: 每500ms切换一次 --- */
    if (edit_active && (uint32_t)(now - edit_blink_tick) >= 500) {
      edit_blink_tick = now;
      edit_blink = !edit_blink;
      need_redraw = 1;
    }

    /* --- 每秒刷新OLED --- */
    uint8_t csec = (uint8_t)((now / 1000) % 60);         /* 计算当前秒数: now/1000取秒, %60取0~59 */
    if (csec != last_sec) {                              /* 秒数发生变化(即每1秒) */
      last_sec = csec;                                   /* 更新上次秒数 */
      need_redraw = 1;                                   /* 设置刷新标志: 触发OLED重绘 */
    }

    if (need_redraw) {                                   /* 需要刷新OLED显示 */
      /* EMI保护期间跳过OLED刷新, 防止I2C总线通讯时被继电器电磁干扰导致卡死 */
      if (now < emi_protection_until) {
        /* EMI保护窗口内: 跳过本次刷新, need_redraw将在下次秒变化时再次触发 */
      } else if (HAL_I2C_IsDeviceReady(&hi2c1, OLED_I2C_ADDR, 3, 10) == HAL_OK) {
        /* RTC延迟写入: 编辑模式修改的RTC值在此安全写入(避免在按键处理中卡死) */
        if (rtc_save_pending) {
          RTC_TimeTypeDef rst;
          RTC_DateTypeDef rsd;
          rsd.Year     = rtc_year;
          rsd.Month    = rtc_month;
          rsd.Date     = rtc_day;
          rsd.WeekDay  = RTC_WEEKDAY_MONDAY;
          rst.Hours    = rtc_hour;
          rst.Minutes  = rtc_min;
          rst.Seconds  = rtc_sec;
          rst.SubSeconds   = 0;
          rst.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
          rst.StoreOperation = RTC_STOREOPERATION_RESET;
          __HAL_RTC_WRITEPROTECTION_DISABLE(&hrtc);
          HAL_RTC_WaitForSynchro(&hrtc);
          HAL_RTC_SetTime(&hrtc, &rst, RTC_FORMAT_BCD);
          HAL_RTC_SetDate(&hrtc, &rsd, RTC_FORMAT_BCD);
          __HAL_RTC_WRITEPROTECTION_ENABLE(&hrtc);
          rtc_save_pending = 0;
        }
        /* I2C设备就绪: 读取RTC时间(内部RTC, 快速读取) */
        RTC_TimeTypeDef st;
        RTC_DateTypeDef sd;
        HAL_RTC_GetTime(&hrtc, &st, RTC_FORMAT_BCD);
        HAL_RTC_GetDate(&hrtc, &sd, RTC_FORMAT_BCD);
        /* 启动500ms时间预算, 超时则OLED函数自动中止, 释放主循环 */
        oled_timeout_tick = now;                          /* 记录刷新开始时间戳 */
        oled_timeout_enabled = 1;                         /* 启用超时控制 */
        float display_wl = (disp_mode == 4) ? sim_water_level : water_level_cm;  /* 水位模式使用模拟水位, 其他模式使用真实水位 */
        oled_redraw(disp_mode, temperature, ph_value, turb_pct,
                    temp_a, ph_a, water_a, turb_a, display_wl, water_low, pump_state, hcsr04_fault, water_high,
                    st.Hours, st.Minutes, st.Seconds, sd.Year, sd.Month, sd.Date, air_pump_state);
        oled_timeout_enabled = 0;                         /* 刷新完成, 关闭超时控制 */
        need_redraw = 0;                                 /* 清除刷新标志(刷新成功) */
        /* 如果因超时刷新未完成, need_redraw将在下次秒变化时再次触发 */
      }
      /* I2C设备未就绪: 跳过刷新, 主循环继续运行, 不影响按键/传感器/水泵控制 */
    }

    /* --- 追光模块更新 (BDS300舵机) --- */
    SolarTracker_Update();                               /* 追光模块主循环更新: 读取光敏、计算方向、驱动舵机 */

    /* --- 绿色LED指示: 正常运行慢闪(500ms), 水泵运行快闪(200ms) --- */
    {
      uint32_t interval = pump_state ? 200 : 500;        /* 水泵运行时快闪提示 */
      if (now - led_tick >= interval) {                   /* 距上次翻转≥间隔 */
        led_tick = now;                                   /* 更新时间戳 */
        BSP_LED_Toggle(LED_GREEN);                        /* 翻转绿色LED */
      }
    }
  }
}

/*
 * 系统时钟配置函数
 * 使用MSI(多速内部振荡器)作为PLL源时钟，通过PLL倍频到160MHz
 * HCLK = SYSCLK = 160MHz (系统时钟和AHB总线时钟)
 * PCLK1 = PCLK2 = PCLK3 = 160MHz (APB总线时钟)
 * TIM3在APB1上，因此定时器时钟也是160MHz
 * 配置步骤: 设置电压调节器→配置振荡器→配置PLL→配置系统时钟
 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef o = {0};                       /* RCC振荡器初始化结构体: 先全部清零 */
  RCC_ClkInitTypeDef c = {0};                       /* RCC时钟初始化结构体: 先全部清零 */

  /* 设置电压调节器为Scale1(最高性能模式，支持160MHz) */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK) Error_Handler(); /* 电压调节失败→停机 */

  /* 配置振荡器: HSI(高速内部16MHz) + LSI(低速内部32KHz) + MSI(多速内部4MHz) */
  o.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_MSI; /* 选择要配置的振荡器类型 */
  o.HSIState = RCC_HSI_ON;                          /* HSI: 开启(用作ADC时钟源) */
  o.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT; /* HSI校准值: 使用默认值 */
  o.LSIState = RCC_LSI_ON;                          /* LSI: 开启(用作RTC时钟源) */
  o.MSIState = RCC_MSI_ON;                          /* MSI: 开启(用作PLL时钟源) */
  o.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT; /* MSI校准值: 使用默认值 */
  o.MSIClockRange = RCC_MSIRANGE_0;                 /* MSI频率范围: 约4MHz */
  o.LSIDiv = RCC_LSI_DIV1;                          /* LSI不分频 */

  /* 配置PLL: MSI(4MHz) → PLLM(÷3) → PLLN(×10) → PLLP(÷2) → PLLR(÷1) → 160MHz */
  o.PLL.PLLState = RCC_PLL_ON;                      /* PLL: 开启 */
  o.PLL.PLLSource = RCC_PLLSOURCE_MSI;              /* PLL时钟源: MSI多速内部振荡器 */
  o.PLL.PLLMBOOST = RCC_PLLMBOOST_DIV4;             /* PLLM前分频器: ÷4 (MSI先÷4再进PLL) */
  o.PLL.PLLM = 3;                                   /* PLLM分频系数: 3 (VCO输入=MSI/4/M=?) */
  o.PLL.PLLN = 10;                                  /* PLLN倍频系数: 10 (VCO输出=输入×N) */
  o.PLL.PLLP = 2;                                   /* PLLP分频系数: 2 (PLLP输出=VCO/P) */
  o.PLL.PLLQ = 2;                                   /* PLLQ分频系数: 2 (PLLQ输出=VCO/Q) */
  o.PLL.PLLR = 1;                                   /* PLLR分频系数: 1 (PLLR输出=VCO/R=SYSCLK) */
  o.PLL.PLLRGE = RCC_PLLVCIRANGE_1;                 /* PLL VCO输入范围: 范围1 */
  o.PLL.PLLFRACN = 0;                               /* PLL分数分频: 0(不使用分数分频) */
  if (HAL_RCC_OscConfig(&o) != HAL_OK) Error_Handler(); /* 应用振荡器配置: 失败则停机 */

  /* 配置系统时钟: SYSCLK = PLLR = 160MHz, HCLK = PCLK1 = PCLK2 = PCLK3 = 160MHz */
  c.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |                   /* 选择要配置的时钟类型 */
                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_PCLK3; /* HCLK+SYSCLK+所有APB时钟 */
  c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;          /* 系统时钟源: PLL输出 */
  c.AHBCLKDivider = RCC_SYSCLK_DIV1;                /* AHB预分频: ÷1 → HCLK=SYSCLK=160MHz */
  c.APB1CLKDivider = RCC_HCLK_DIV1;                 /* APB1预分频: ÷1 → PCLK1=HCLK=160MHz(TIM3在此总线) */
  c.APB2CLKDivider = RCC_HCLK_DIV1;                 /* APB2预分频: ÷1 → PCLK2=HCLK=160MHz */
  c.APB3CLKDivider = RCC_HCLK_DIV1;                 /* APB3预分频: ÷1 → PCLK3=HCLK=160MHz */
  if (HAL_RCC_ClockConfig(&c, FLASH_LATENCY_4) != HAL_OK) Error_Handler(); /* 应用时钟配置: FLASH等待周期=4(160MHz需要) */
}

/* 系统电源配置: 使用SMPS(开关电源)供电，比LDO效率更高 */
static void SystemPower_Config(void)
{
  if (HAL_PWREx_ConfigSupply(PWR_SMPS_SUPPLY) != HAL_OK) Error_Handler(); /* 配置SMPS供电: 失败则停机 */
}

/* 错误处理函数: 关闭全局中断，进入死循环等待看门狗复位或手动复位 */
void Error_Handler(void)
{
  __disable_irq();                                  /* 关闭所有中断 */
  while (1) {}                                      /* 死循环: 等待看门狗复位 或 手动复位 */
}

#ifdef USE_FULL_ASSERT
/* 断言失败处理函数: 仅在USE_FULL_ASSERT宏定义时编译 */
void assert_failed(uint8_t *file, uint32_t line)    /* 参数: 文件名, 行号 */
{
  /* 用户可在此添加断言失败处理代码，如打印文件名和行号 */
}
#endif /* USE_FULL_ASSERT */
