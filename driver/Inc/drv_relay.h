#ifndef __DRV_RELAY_H__
#define __DRV_RELAY_H__

#include <rtthread.h>

/*
 * 继电器轻量驱动（不注册 rt_device）
 *
 * 为什么不做成 rt_device：
 *   3 路继电器本质就是 3 个推挽输出 IO，没有数据流、没有阻塞读写语义；
 *   应用层只需要“开/关/读状态/全关”，做成 rt_device 反而多一层 open/read/control。
 *   按项目约定：纯开关量的简单器件用轻量模块，带采样/滤波/时序状态机的器件才注册 rt_device。
 *
 * 硬件映射（均为高电平有效）：
 *   - 压缩机 RY1：PB12 -> ULN2003 IN6 -> OUT6 -> Y1
 *   - AC 风机 RY2：PC8  -> ULN2003 IN5 -> OUT5 -> Y2
 *   - 臭氧 = LED_G 端子：PB15（丝印曾把 PB14/PB15 标反，实测 PB15 输出 24V）
 *
 * 引脚统一走 RT-Thread PIN 框架（rt_pin_mode / rt_pin_write / rt_pin_read），
 * 不直接操作 GPIO 寄存器，方便以后换板子时只改引脚宏。
 */

typedef enum
{
    DRV_RELAY_CH_COMPRESSOR = 0,        /* 压缩机 RY1：PB12 */
    DRV_RELAY_CH_AC_FAN,                /* AC 风机 RY2：PC8 */
    DRV_RELAY_CH_OZONE,                 /* 臭氧（LED_G 端子）：PB15 */

    DRV_RELAY_CH_MAX                    /* 通道总数，新增通道只在枚举和硬件表里加 */
} drv_relay_channel_t;

#define DRV_RELAY_CHANNEL_COUNT         ((rt_uint32_t)DRV_RELAY_CH_MAX)

/* 影子状态（只读诊断；on 为逻辑状态 1=开 0=关） */
typedef struct
{
    rt_uint8_t  on[DRV_RELAY_CH_MAX];               /* 每路当前逻辑状态 */
    rt_uint32_t switch_count[DRV_RELAY_CH_MAX];     /* 状态切换次数，诊断用 */
} drv_relay_data_t;

/* 初始化（内部自检硬件表，所有通道默认关闭）
 * 返回：RT_EOK 成功；-RT_EIO 硬件表自检失败；其他负值为 RT-Thread 错误码 */
int drv_relay_init(void);

/* 设置某通道开关；on 只能是 0 或 1
 * 返回：RT_EOK 成功；-RT_EINVAL 参数非法；-RT_EIO 未初始化 */
int drv_relay_set(drv_relay_channel_t ch, rt_uint8_t on);

/* 读取某通道逻辑状态
 * 返回：RT_EOK 成功；-RT_EINVAL 参数非法；-RT_EIO 未初始化 */
int drv_relay_get(drv_relay_channel_t ch, rt_uint8_t *on);

/* 全部关闭（故障/急停安全输出，未初始化时静默返回） */
void drv_relay_all_off(void);

/* 返回影子状态指针（只读） */
const drv_relay_data_t *drv_relay_get_data(void);

#endif /* __DRV_RELAY_H__ */