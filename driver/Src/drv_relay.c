#include "drv_relay.h"

#include <rtdevice.h>
#include <board.h>

#define DBG_TAG    "drv_relay"
#define DBG_LVL    DBG_INFO
#include <rtdbg.h>

/*
 * 硬件描述表
 * 引脚编号用 GET_PIN(端口, 引脚号) 在函数里生成（放到静态 const 初始化里
 * 会受 C 常量表达式限制，因此表里只放名称和有效电平）。
 */
typedef struct
{
    const char   *name;                 /* 诊断名 */
    rt_uint8_t    active_level;         /* 1=高电平有效，0=低电平有效 */
} relay_hw_t;

static const relay_hw_t s_relay_hw[DRV_RELAY_CH_MAX] =
{
    /* 压缩机 RY1：PB12 -> ULN2003 IN6 -> OUT6 -> Y1；线圈 +12V 低边，高有效 */
    [DRV_RELAY_CH_COMPRESSOR] =
    {
        .name         = "compressor",
        .active_level = 1U,
    },

    /* AC 风机 RY2：PC8 -> ULN2003 IN5 -> OUT5 -> Y2；线圈 +12V 低边，高有效 */
    [DRV_RELAY_CH_AC_FAN] =
    {
        .name         = "ac_fan",
        .active_level = 1U,
    },

    /* 臭氧 = LED_G 端子：PB15。丝印曾把 PB14/PB15 标反，实测 PB15 稳定输出 24V */
    [DRV_RELAY_CH_OZONE] =
    {
        .name         = "ozone",
        .active_level = 1U,
    },
};

static drv_relay_data_t s_relay_data;
static rt_bool_t        s_relay_inited = RT_FALSE;

/* 逻辑通道 -> RT-Thread PIN 框架引脚编号 */
static rt_base_t relay_pin_get(drv_relay_channel_t ch)
{
    switch (ch)
    {
    case DRV_RELAY_CH_COMPRESSOR:
        return GET_PIN(B, 12);
    case DRV_RELAY_CH_AC_FAN:
        return GET_PIN(C, 8);
    case DRV_RELAY_CH_OZONE:
        return GET_PIN(B, 15);
    default:
        return -1;
    }
}

/* 按有效电平把逻辑 on/off 转成 PIN 框架的 PIN_HIGH/PIN_LOW */
static void relay_hw_write(drv_relay_channel_t ch, rt_uint8_t on)
{
    rt_base_t pin;
    rt_uint8_t level;

    pin = relay_pin_get(ch);
    if (pin < 0)
    {
        return;
    }

    level = (on != 0U) ? 1U : 0U;
    if (s_relay_hw[ch].active_level == 0U)
    {
        level = (level != 0U) ? 0U : 1U;
    }

    rt_pin_write(pin, (level != 0U) ? PIN_HIGH : PIN_LOW);
}

/* 检查硬件表：不能缺项、引脚不能重复、有效电平只能是 0/1 */
static int relay_table_check(void)
{
    rt_uint32_t i;
    rt_uint32_t j;
    rt_base_t pin_i;
    rt_base_t pin_j;

    for (i = 0U; i < DRV_RELAY_CHANNEL_COUNT; i++)
    {
        pin_i = relay_pin_get((drv_relay_channel_t)i);

        if (s_relay_hw[i].name == RT_NULL)
        {
            return -RT_EIO;
        }
        if (pin_i < 0)
        {
            return -RT_EIO;
        }
        if (s_relay_hw[i].active_level > 1U)
        {
            return -RT_EIO;
        }

        for (j = i + 1U; j < DRV_RELAY_CHANNEL_COUNT; j++)
        {
            pin_j = relay_pin_get((drv_relay_channel_t)j);
            if (pin_i == pin_j)
            {
                return -RT_EIO;
            }
        }
    }

    return RT_EOK;
}

int drv_relay_init(void)
{
    rt_uint32_t i;
    int ret;

    if (s_relay_inited)
    {
        return RT_EOK;
    }

    ret = relay_table_check();
    if (ret != RT_EOK)
    {
        LOG_E("relay hw table check failed");
        return ret;
    }

    rt_memset(&s_relay_data, 0, sizeof(s_relay_data));

    /* 先把输出锁存器写成“关”，再切推挽输出：
     * 避免引脚从复位后的浮空/输入状态切到输出的瞬间输出高电平，
     * 导致继电器上电误吸合。 */
    for (i = 0U; i < DRV_RELAY_CHANNEL_COUNT; i++)
    {
        relay_hw_write((drv_relay_channel_t)i, 0U);
    }
    for (i = 0U; i < DRV_RELAY_CHANNEL_COUNT; i++)
    {
        rt_pin_mode(relay_pin_get((drv_relay_channel_t)i), PIN_MODE_OUTPUT);
    }
    for (i = 0U; i < DRV_RELAY_CHANNEL_COUNT; i++)
    {
        relay_hw_write((drv_relay_channel_t)i, 0U);
    }

    s_relay_inited = RT_TRUE;
    LOG_I("relay inited (%u channels)", (rt_uint32_t)DRV_RELAY_CH_MAX);
    return RT_EOK;
}

int drv_relay_set(drv_relay_channel_t ch, rt_uint8_t on)
{
    rt_uint8_t old_on;
    rt_base_t level;

    if ((rt_uint32_t)ch >= DRV_RELAY_CHANNEL_COUNT)
    {
        return -RT_EINVAL;
    }
    if (on > 1U)
    {
        return -RT_EINVAL;
    }
    if (!s_relay_inited)
    {
        return -RT_EIO;
    }

    /* 关中断做“读旧状态 -> 写引脚 -> 更新影子状态”，
     * 避免多线程/中断同时操作同一路时切换计数错乱。 */
    level  = rt_hw_interrupt_disable();
    old_on = s_relay_data.on[ch];

    relay_hw_write(ch, on);
    s_relay_data.on[ch] = on;
    if (old_on != on)
    {
        s_relay_data.switch_count[ch]++;
    }

    rt_hw_interrupt_enable(level);
    return RT_EOK;
}

int drv_relay_get(drv_relay_channel_t ch, rt_uint8_t *on)
{
    rt_base_t level;

    if ((rt_uint32_t)ch >= DRV_RELAY_CHANNEL_COUNT || on == RT_NULL)
    {
        return -RT_EINVAL;
    }
    if (!s_relay_inited)
    {
        return -RT_EIO;
    }

    level = rt_hw_interrupt_disable();
    *on = s_relay_data.on[ch];
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

void drv_relay_all_off(void)
{
    rt_uint32_t i;
    rt_base_t level;

    if (!s_relay_inited)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    for (i = 0U; i < DRV_RELAY_CHANNEL_COUNT; i++)
    {
        relay_hw_write((drv_relay_channel_t)i, 0U);
        if (s_relay_data.on[i] != 0U)
        {
            s_relay_data.switch_count[i]++;
        }
        s_relay_data.on[i] = 0U;
    }
    rt_hw_interrupt_enable(level);
}

const drv_relay_data_t *drv_relay_get_data(void)
{
    return &s_relay_data;
}