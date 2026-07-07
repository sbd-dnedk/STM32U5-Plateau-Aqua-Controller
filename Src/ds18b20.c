/*
 * ds18b20.c - DS18B20 数字温度传感器驱动实现 (1-Wire单总线协议)
 *
 * 硬件: DS18B20接在PA0，通过1-Wire协议通信
 * 时序: 使用DWT(Cycle Counter)实现精确微秒级延时
 * 1-Wire时序要求:
 *   复位脉冲: 主机拉低≥480μs → 释放 → 等待从机应答60~240μs
 *   写1: 主机拉低1~15μs → 释放≥60μs
 *   写0: 主机拉低≥60μs → 释放≥1μs
 *   读:  主机拉低1~15μs → 释放 → 在15μs内采样
 *
 * 中断保护: 使用BASEPRI屏蔽优先级1-15的中断, SysTick(优先级0)仍可触发
 *   避免HAL_GetTick漂移, 同时保证1-Wire微秒级时序精度
 *
 * 非阻塞模式: DS18B20_StartConversion / IsConversionDone / ReadResult
 *   将750ms的等待时间分散到主循环中，不会阻塞其他传感器采集
 */
#include "ds18b20.h"

volatile uint32_t DWT_Counter = 0;       /* DWT计数器(用于延时) */

/* 微秒级延时函数: 基于DWT Cycle Counter实现精确延时 */
void DS18B20_DelayUs(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;                              /* 记录起始计数值 */
  uint32_t ticks = us * (SystemCoreClock / 1000000);          /* 计算所需时钟周期数 */
  while ((DWT->CYCCNT - start) < ticks);                      /* 等待达到目标周期数 */
}

/* 初始化DWT(Cycle Counter): 用于微秒级精确延时 */
static void DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;             /* 使能DWT跟踪 */
  DWT->CYCCNT = 0;                                            /* 清零计数器 */
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;                        /* 使能CYCCNT */
}

/* 写引脚电平: 通过开漏输出实现1-Wire总线电平控制 */
static void DS18B20_WritePin(uint8_t level)
{
  HAL_GPIO_WritePin(DS18B20_GPIO_PORT, DS18B20_GPIO_PIN,
                   level ? GPIO_PIN_SET : GPIO_PIN_RESET);    /* 1=高电平, 0=低电平 */
}

/* 读引脚电平: 读取1-Wire总线当前状态 */
static uint8_t DS18B20_ReadPin(void)
{
  return HAL_GPIO_ReadPin(DS18B20_GPIO_PORT, DS18B20_GPIO_PIN);  /* 返回引脚电平 */
}

/* 1-Wire复位脉冲: 主机拉低总线500μs，释放后检测从机应答 */
/* 使用BASEPRI屏蔽优先级1-15的中断, 允许SysTick(优先级0)继续触发, 防止HAL_GetTick漂移 */
static uint8_t DS18B20_Reset(void)
{
  uint8_t presence;
  __set_BASEPRI(0x10);                          /* 屏蔽优先级≥1的中断, SysTick(优先级0)不受影响 */
  DS18B20_WritePin(0);                          /* 主机拉低总线 */
  DS18B20_DelayUs(500);                         /* 保持低电平≥480μs */
  DS18B20_WritePin(1);                          /* 释放总线(上拉电阻拉高) */
  DS18B20_DelayUs(60);                          /* 等待从机应答 */
  presence = !DS18B20_ReadPin();                /* 读取应答: 0=有设备应答, 1=无设备 */
  __set_BASEPRI(0x00);                          /* 恢复所有中断 */
  DS18B20_DelayUs(440);                         /* 等待复位完成(总时序≥960μs) */
  return presence;                              /* 返回应答状态: 1=检测到设备, 0=未检测到 */
}

/* 写1字节到DS18B20: 低位先发(LSB first), 使用BASEPRI保护时序 */
static void DS18B20_WriteByte(uint8_t data)
{
  uint8_t i;
  __set_BASEPRI(0x10);                          /* 屏蔽优先级≥1的中断, SysTick不受影响 */
  for(i = 0; i < 8; i++)
  {
    DS18B20_WritePin(0);                        /* 拉低总线开始写时序 */
    DS18B20_DelayUs(5);                         /* 保持低电平5μs */
    DS18B20_WritePin(data & 0x01);              /* 发送当前位(最低位) */
    DS18B20_DelayUs(60);                        /* 保持≥60μs等待从机采样 */
    DS18B20_WritePin(1);                        /* 释放总线 */
    DS18B20_DelayUs(2);                         /* 恢复时间≥1μs */
    data >>= 1;                                 /* 右移，准备发送下一位 */
  }
  __set_BASEPRI(0x00);                          /* 恢复所有中断 */
}

/* 从DS18B20读取1字节: 低位先收(LSB first), 使用BASEPRI保护时序 */
static uint8_t DS18B20_ReadByte(void)
{
  uint8_t i, data = 0;
  __set_BASEPRI(0x10);                          /* 屏蔽优先级≥1的中断, SysTick不受影响 */
  for(i = 0; i < 8; i++)
  {
    DS18B20_WritePin(0);                        /* 拉低总线开始读时序 */
    DS18B20_DelayUs(2);                         /* 保持低电平2μs */
    DS18B20_WritePin(1);                        /* 释放总线 */
    DS18B20_DelayUs(8);                         /* 等待8μs后采样 */
    data |= (DS18B20_ReadPin() << i);           /* 读取当前位，移入data */
    DS18B20_DelayUs(50);                       /* 等待50μs完成读时序(总≥60μs) */
  }
  __set_BASEPRI(0x00);                          /* 恢复所有中断 */
  return data;                                  /* 返回读取的字节 */
}

/* 初始化DS18B20: 配置GPIO为开漏输出，初始化DWT，复位传感器 */
void DS18B20_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};       /* GPIO初始化结构体 */
  __HAL_RCC_GPIOA_CLK_ENABLE();                 /* 使能GPIOA时钟 */

  DWT_Init();                                   /* 初始化DWT(用于微秒延时) */

  /* 将SysTick设为最高优先级(0): 使1-Wire临界区中SysTick仍可触发, 防止HAL_GetTick漂移 */
  NVIC_SetPriority(SysTick_IRQn, 0);

  GPIO_InitStruct.Pin = DS18B20_GPIO_PIN;       /* 引脚: PA0 */
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;   /* 开漏输出模式(1-Wire总线要求) */
  GPIO_InitStruct.Pull = GPIO_PULLUP;           /* 上拉电阻(1-Wire总线空闲时高电平) */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH; /* 高速模式 */
  HAL_GPIO_Init(DS18B20_GPIO_PORT, &GPIO_InitStruct);  /* 应用GPIO配置 */

  DS18B20_Reset();                              /* 复位传感器，检测设备是否存在 */
}

/* 阻塞式温度读取(旧版): 完整执行一次温度转换+读取，约750ms */
float DS18B20_ReadTemperature(void)
{
  uint16_t raw_temp;                            /* 原始温度值(12位有符号) */
  uint8_t retry;                                /* 重试次数 */

  for(retry = 0; retry < 3; retry++)            /* 最多重试3次 */
  {
    if (!DS18B20_Reset()) continue;             /* 复位失败则重试 */

    DS18B20_WriteByte(0xCC);                    /* SKIP ROM命令: 跳过ROM地址匹配 */
    DS18B20_WriteByte(0x44);                    /* CONVERT T命令: 启动温度转换 */
    HAL_Delay(750);                             /* 等待转换完成(12位分辨率需750ms) */

    if (!DS18B20_Reset()) continue;             /* 复位失败则重试 */

    DS18B20_WriteByte(0xCC);                    /* SKIP ROM命令 */
    DS18B20_WriteByte(0xBE);                    /* READ SCRATCHPAD命令: 读取暂存器 */
    raw_temp = DS18B20_ReadByte();              /* 读取温度低字节 */
    raw_temp |= (DS18B20_ReadByte() << 8);      /* 读取温度高字节，组合成16位值 */

    if (raw_temp == 0xFFFF || raw_temp == 0x0000) continue;  /* 无效数据则重试 */

    if (raw_temp & 0x8000)                      /* 检查符号位: 1=负温度 */
    {
      raw_temp = ~raw_temp + 1;                 /* 取补码得到绝对值 */
      return -(float)raw_temp / 16.0f;          /* 负温度: 除以16得到实际°C */
    }
    return (float)raw_temp / 16.0f;             /* 正温度: 除以16得到实际°C */
  }

  return -999.0f;                               /* 3次重试均失败，返回错误码 */
}

/* ── 非阻塞式DS18B20 API ──────────────────────────────────────────── */

static uint32_t ds18b20_conv_tick = 0;          /* 温度转换启动时间戳 */
static uint8_t  ds18b20_conv_active = 0;        /* 转换状态: 0=空闲, 1=转换中 */

/* 启动温度转换(非阻塞): 发送转换命令后立即返回，不等待750ms */
void DS18B20_StartConversion(void)
{
  if (ds18b20_conv_active) return;              /* 已有转换在进行中，忽略 */
  if (!DS18B20_Reset()) return;                 /* 复位失败，忽略 */
  DS18B20_WriteByte(0xCC);                      /* SKIP ROM命令 */
  DS18B20_WriteByte(0x44);                      /* CONVERT T命令: 启动温度转换 */
  ds18b20_conv_tick = HAL_GetTick();            /* 记录启动时间 */
  ds18b20_conv_active = 1;                      /* 标记转换进行中 */
}

/* 检查转换是否完成(非阻塞): 判断是否已过750ms */
uint8_t DS18B20_IsConversionDone(void)
{
  if (!ds18b20_conv_active) return 0;           /* 未在转换中，返回0 */
  return (HAL_GetTick() - ds18b20_conv_tick >= 750);  /* 已过750ms→转换完成 */
}

/* 读取转换结果(非阻塞): 必须在IsConversionDone返回1后调用 */
float DS18B20_ReadResult(void)
{
  uint16_t raw_temp;                            /* 原始温度值 */
  ds18b20_conv_active = 0;                      /* 清除转换标志 */

  if (!DS18B20_Reset()) return -999.0f;         /* 复位失败，返回错误码 */

  DS18B20_WriteByte(0xCC);                      /* SKIP ROM命令 */
  DS18B20_WriteByte(0xBE);                      /* READ SCRATCHPAD命令 */
  raw_temp = DS18B20_ReadByte();                /* 读取温度低字节 */
  raw_temp |= (DS18B20_ReadByte() << 8);        /* 读取温度高字节 */

  if (raw_temp == 0xFFFF || raw_temp == 0x0000) return -999.0f;  /* 无效数据 */

  if (raw_temp & 0x8000) {                      /* 负温度处理 */
    raw_temp = ~raw_temp + 1;                   /* 取补码 */
    return -(float)raw_temp / 16.0f;            /* 返回负温度 */
  }
  return (float)raw_temp / 16.0f;               /* 返回正温度 */
}