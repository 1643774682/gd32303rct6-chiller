#ifndef __DRV_FLOW_H__
#define __DRV_FLOW_H__

#include <rtthread.h>
#include <rtdevice.h>

/*
 * 2 路水流量计驱动（注册为自定义 rt_device: "flow"）
 *
 * 硬件：霍尔流量计脉冲输出
 *   - 流量 1 / SL1：PB4 / EXTI4，下降沿计数
 *   - 流量 2 / SL2：PB5 / EXTI5_9，下降沿计数
 *
 * 实现要点：
 *   1) PB4 复位后是 JTAG NJTRST，需要打开 AFIO 时钟并做 SWJ 重映射
 *      （GPIO_SWJ_SWDPENABLE_REMAP：关 JTAG、保留 SWD，释放 PB4）；
 *   2) 脉冲边沿中断走 RT-Thread PIN 框架：
 *      rt_pin_attach_irq() 绑定回调 + rt_pin_irq_enable() 开中断；
 *      注意：共享 drv_gpio.c 在 GD32F30x 上 pin_index.exit_line 恒为 0，
 *      gd32_pin_irq_enable() 内部的 exti_init(0, ...) 不会打开 EXTI4/EXTI5，
 *      因此 drv_flow.c 在 rt_pin_irq_enable() 之后补配真实 EXTI 线
 *      （EXTI4/PB4、EXTI5/PB5，下降沿），详见 drv_flow.c 注释；
 *   3) 1s 计算由驱动内部 1s 周期软定时器完成，应用层 open 后直接读结果即可；
 *   4) 算法与旧裸机 driver_flow.c 一致：每秒取脉冲快照并清零，raw = pulses / 1.4，
 *      再做 5 点滑动平均，低于阈值置 is_low=1。
 *
 * 使用方式：
 *   rt_device_t dev = rt_device_find(DRV_FLOW_DEV_NAME);
 *   rt_device_open(dev, RT_DEVICE_OFLAG_RDWR);
 *   rt_device_read(dev, 0, &flow_data, sizeof(flow_data));
 *   或 rt_device_control(dev, DRV_FLOW_CMD_GET_DATA, &flow_data);
 */

/* 设备注册名 */
#define DRV_FLOW_DEV_NAME               "flow"

/* 逻辑通道（顺序不能改，应用层按这个下标取值） */
typedef enum
{
    DRV_FLOW_CH_1 = 0,                  /* 流量 1 / SL1 / PB4 */
    DRV_FLOW_CH_2,                      /* 流量 2 / SL2 / PB5 */

    DRV_FLOW_CH_MAX                     /* 通道总数 */
} drv_flow_channel_t;

#define DRV_FLOW_CHANNEL_COUNT          ((rt_uint32_t)DRV_FLOW_CH_MAX)

/* 参数常量（与旧裸机 driver_flow.h 一致） */
#define DRV_FLOW_FILTER_SIZE            (5U)        /* 滑动平均窗口 */
#define DRV_FLOW_DEFAULT_THRESHOLD_LPM  (5)         /* 默认低流量阈值，单位 L/min */
#define DRV_FLOW_THRESHOLD_MAX_LPM      (150)       /* 阈值上限 */
#define DRV_FLOW_PULSE_PER_LPM          (1.4f)      /* 1 L/min 对应 1.4 pulse/s */
#define DRV_FLOW_CALC_PERIOD_MS         (1000U)     /* 1s 计算一次 */

/* 单通道数据 */
typedef struct
{
    float      rate_lpm;                /* 5 点滑动平均后的流量，单位 L/min */
    float      freq_hz;                 /* 上一个完整 1s 窗口内的脉冲数，pulse/s */
    float      pulse_per_lpm;           /* 本通道使用的 K 系数 */
    rt_int16_t judge_threshold;         /* 低流量阈值，单位 L/min，0~150 */
    rt_uint8_t is_low;                  /* 1=当前流量低于阈值，0=正常 */
    rt_uint32_t pulse_count;            /* 上一个完整 1s 窗口的脉冲数 */
    rt_uint32_t total_pulses;           /* 到上一次计算为止的累计脉冲数 */
    rt_uint8_t sensor_ok;               /* 1=驱动已初始化 */
    rt_uint8_t initialized;             /* 1=本通道完成初始化 */
    rt_uint32_t calc_count;             /* 1s 计算次数 */
} drv_flow_channel_data_t;

/* 全部通道数据（read 返回这个结构） */
typedef struct
{
    drv_flow_channel_data_t channel[DRV_FLOW_CH_MAX];
} drv_flow_data_t;

/* DRV_FLOW_CMD_GET_CHANNEL 参数 */
typedef struct
{
    drv_flow_channel_t       ch;        /* 输入：通道号 */
    drv_flow_channel_data_t *out;       /* 输入：输出缓冲地址 */
} drv_flow_get_arg_t;

/* DRV_FLOW_CMD_SET_THRESHOLD 参数 */
typedef struct
{
    drv_flow_channel_t ch;              /* 输入：通道号 */
    rt_int16_t         lpm;             /* 输入：新阈值 0~150 L/min */
} drv_flow_threshold_arg_t;

/* DRV_FLOW_CMD_RESET_FILTER 参数 */
typedef struct
{
    drv_flow_channel_t ch;              /* 输入：要清空滑动窗口的通道 */
} drv_flow_ch_arg_t;

/* DRV_FLOW_CMD_GET_TOTAL_PULSES 参数 */
typedef struct
{
    drv_flow_channel_t ch;              /* 输入：通道号 */
    rt_uint32_t       *total;           /* 输出：实时累计脉冲数 */
} drv_flow_pulse_arg_t;

/* control 命令字 */
#define DRV_FLOW_CMD_GET_DATA        (RT_DEVICE_CTRL_BASE(Miscellaneous) + 1) /* arg: drv_flow_data_t* */
#define DRV_FLOW_CMD_GET_CHANNEL     (RT_DEVICE_CTRL_BASE(Miscellaneous) + 2) /* arg: drv_flow_get_arg_t* */
#define DRV_FLOW_CMD_SET_THRESHOLD   (RT_DEVICE_CTRL_BASE(Miscellaneous) + 3) /* arg: drv_flow_threshold_arg_t* */
#define DRV_FLOW_CMD_RESET_FILTER    (RT_DEVICE_CTRL_BASE(Miscellaneous) + 4) /* arg: drv_flow_ch_arg_t* */
#define DRV_FLOW_CMD_GET_TOTAL_PULSES (RT_DEVICE_CTRL_BASE(Miscellaneous) + 5) /* arg: drv_flow_pulse_arg_t* */

/* 注册 "flow" 设备（内部创建 1s 计算软定时器，不启动）
 * 返回：RT_EOK 成功；负值为 RT-Thread 错误码 */
int drv_flow_init(void);

#endif /* __DRV_FLOW_H__ */