#ifndef __DRV_ADC_H__
#define __DRV_ADC_H__

#include <rtthread.h>
#include <rtdevice.h>

/*
 * 8 路 NTC 温度采集驱动（注册为自定义 rt_device: "temp_adc"）
 *
 * 硬件链路：
 *   PC3  = ADC0_IN13，模拟输入
 *   PC13/PC14/PC15 = 4051 多路选择器 A0/A1/A2（PC13 这一位硬件反相）
 *   ADC 规则通道配置为软件触发，不占用 TIMER7 等硬件定时器：
 *   RT-Thread 5ms 软定时器("adc_scan")周期回调里调用 adc_software_trigger_enable()
 *   发起一次单次转换，ADC EOC 中断里读值、映射到逻辑通道、切换下一路 4051。
 *
 * 软件算法：
 *   每通道 32 点原始值窗口（约 1.28s 一轮）→ 截尾均值 → NTC 公式换算 →
 *   温度补偿 → 单步变化率限幅 → 输出摄氏/华氏/原始换算值。
 *   驱动内部静态线程每 10ms 调一次温度算法，应用层不 open 时线程不碰数据。
 *
 * 使用方式（与 drv_pwm 一致，走 rt_device 框架）：
 *   rt_device_t dev = rt_device_find(DRV_ADC_DEV_NAME);
 *   rt_device_open(dev, RT_DEVICE_OFLAG_RDONLY);
 *   rt_device_read(dev, 0, &data, sizeof(data));
 *   或 rt_device_control(dev, DRV_ADC_CMD_GET_DATA, &data);
 */

/* 设备注册名 */
#define DRV_ADC_DEV_NAME                "temp_adc"

/* 通道与 NTC 参数（与旧裸机 driver_adc.h 保持一致） */
#define DRV_ADC_CHANNEL_COUNT           8U          /* 温度通道总数 T1~T8 */

#define DRV_ADC_VREF_MV                 3300U       /* ADC 参考 = VDDA 3300mV */
#define DRV_ADC_REF_RESISTOR_OHM        5100U       /* 分压下地电阻 5.1k；NTC 接 +3.3V 侧 */
#define DRV_ADC_NTC_R0_OHM              5000U       /* 默认 NTC 25℃ 标称阻值 5k（T2~T8） */
#define DRV_ADC_NTC_R0_OHM_EXHAUST      50000U      /* 排气 NTC 25℃ 标称阻值 50k */
#define DRV_ADC_NTC_B_VALUE             3470U       /* NTC B 值 */
#define DRV_ADC_NTC_T0_K                298.15f     /* 25℃ 对应绝对温度 K */

#define DRV_ADC_RAW_OPEN_MAX            50U         /* ≤50（约 40mV）判开路/未接 */
#define DRV_ADC_RAW_SHORT_MIN           4000U       /* ≥4000（约 3.22V）判短路 */

#define DRV_ADC_NTC_INVALID             (-1000000)  /* NTC 换算失败标记值 */

/* 滤波与故障判定 */
#define DRV_ADC_TEMP_WIN                32U         /* 每通道滑动窗口样本数（1.28s 一轮） */
#define DRV_ADC_TEMP_TRIM               4U          /* 截尾均值首尾各裁掉的样本数 */

#define DRV_ADC_INVALID_RAW_LATCH       8U          /* 连续 8 个 raw 无效 → 立即判故障(≈320ms) */
#define DRV_ADC_INVALID_WIN_LATCH       3U          /* 连续 3 个窗口换算失败 → 兜底判故障(≈3.8s) */

/* 采样节拍：每路间隔 5ms，8 路一轮 40ms */
#define DRV_ADC_SCAN_PERIOD_MS          5U

/* 温度逻辑通道枚举（顺序必须与 mw_device / 应用层约定一致） */
typedef enum
{
    DRV_ADC_CH_EXHAUST = 0,             /* 排气温度（4051 Y0） */
    DRV_ADC_CH_RETURN,                  /* 回气温度（4051 Y4） */
    DRV_ADC_CH_BEFORE_VALVE,            /* 阀前温度（4051 Y3） */
    DRV_ADC_CH_AFTER_VALVE,             /* 阀后温度（4051 Y2） */
    DRV_ADC_CH_INLET,                   /* 进水温度（4051 Y1） */
    DRV_ADC_CH_OUTLET,                  /* 出水温度（4051 Y5） */
    DRV_ADC_CH_ENV,                     /* 环境温度（4051 Y7） */
    DRV_ADC_CH_RESERVED,                /* 预留温度（4051 Y6） */

    DRV_ADC_CH_MAX
} drv_adc_channel_t;

/* 温度补偿模式 */
typedef enum
{
    DRV_ADC_TEMP_ADJ_NONE = 0,          /* 无补偿 */
    DRV_ADC_TEMP_ADJ_UP,                /* 上调补偿（value_c 传正数） */
    DRV_ADC_TEMP_ADJ_DOWN               /* 下调补偿（value_c 传负数） */
} drv_adc_temp_adj_t;

/* ADC 采集结果（应用层只读拷贝） */
typedef struct
{
    volatile rt_uint16_t raw[DRV_ADC_CHANNEL_COUNT];    /* 各通道最后一次原始值(12位, 中断写) */

    struct
    {
        float   temp_c[DRV_ADC_CHANNEL_COUNT];          /* 摄氏温度（已滤波/补偿/限幅） */
        float   temp_f[DRV_ADC_CHANNEL_COUNT];          /* 华氏温度 */
        rt_int32_t raw_x100[DRV_ADC_CHANNEL_COUNT];     /* 窗口换算值×100(华氏, 未补偿未限幅) */
        rt_uint8_t valid_mask;                          /* bit0~bit7 = 逻辑通道 0~7, 1=有效 */
    } temp;

    struct
    {
        drv_adc_temp_adj_t mode;                        /* 补偿模式 */
        float              value_c;                     /* 补偿量（摄氏度，正=上调，负=下调） */
    } adj;

    volatile rt_uint32_t sample_count;                  /* 累计采样次数（中断写，调试用） */
} drv_adc_data_t;

/* 单通道查询参数（DRV_ADC_CMD_GET_CHANNEL） */
typedef struct
{
    drv_adc_channel_t ch;               /* 输入：逻辑通道号 */
    rt_uint16_t       raw;              /* 输出：最后一次原始值 */
    rt_int32_t        raw_x100;         /* 输出：窗口换算华氏×100 */
    float             temp_c;           /* 输出：摄氏温度 */
    float             temp_f;           /* 输出：华氏温度 */
    rt_uint8_t        valid;            /* 输出：1=有效 0=断线/异常 */
} drv_adc_channel_value_t;

/* 温度补偿设置参数（DRV_ADC_CMD_SET_TEMP_ADJ） */
typedef struct
{
    drv_adc_temp_adj_t mode;            /* NONE / UP / DOWN */
    float              value_c;         /* 补偿量（摄氏度，UP 传正数，DOWN 传负数） */
} drv_adc_temp_adj_cmd_t;

/* control 命令字 */
#define DRV_ADC_CMD_GET_DATA      (RT_DEVICE_CTRL_BASE(ADC) + 1)  /* arg: drv_adc_data_t* */
#define DRV_ADC_CMD_GET_CHANNEL   (RT_DEVICE_CTRL_BASE(ADC) + 2)  /* arg: drv_adc_channel_value_t* */
#define DRV_ADC_CMD_SET_TEMP_ADJ  (RT_DEVICE_CTRL_BASE(ADC) + 3)  /* arg: drv_adc_temp_adj_cmd_t* */
#define DRV_ADC_CMD_SERVICE       (RT_DEVICE_CTRL_BASE(ADC) + 4)  /* arg: RT_NULL，手动跑一次算法(调试) */

/* 注册 "temp_adc" 设备并启动内部温度算法线程
 * 返回：RT_EOK 成功；负值为 RT-Thread 错误码 */
int drv_adc_init(void);

#endif /* __DRV_ADC_H__ */