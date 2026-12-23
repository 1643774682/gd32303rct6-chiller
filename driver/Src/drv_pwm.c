#include "drv_pwm.h"
#include "gd32f30x.h"



#ifndef RT_USING_DEVICE_OPS
#error "drv_pwm requires RT_USING_DEVICE_OPS enabled in rtconfig.h"
#endif

#define DBG_TAG    "drv_pwm"
#define DBG_LVL    DBG_INFO
#include <rtdbg.h>



#define PWM_ARR_MAX                     (65535U)
#define PWM_PSC_MAX                     (65535U)
#define PWM_TARGET_ARR                  (9999U)     /* 期望 ARR 接近 9999，1% 才有约 100 个计数 */
#define PWM_MIN_ARR_FOR_1_PERCENT       (99U)       /* ARR 至少 99，否则 1% 会变成 0 个计数 */

#if (DRV_PWM_DUTY_MAX > 100U)
#error "DRV_PWM_DUTY_MAX 不能超过 100"
#endif

/* 内部底层函数返回值（不出现在头文件，应用层只看 rt_device 返回值） */
#define DRV_PWM_OK                      (0)
#define DRV_PWM_ERR_PARAM               (-1)    /* 参数非法/空指针/占空比越界 */
#define DRV_PWM_ERR_FREQ                (-2)    /* 频率无法用当前 16 位定时器实现 */
#define DRV_PWM_ERR_CONFIG              (-3)    /* 硬件表缺项/引脚冲突/配置失败 */



//硬件描述表
typedef struct
{
    const char        *dev_name;         /* rt_device 注册名，同时也是诊断名 */
    uint32_t           ctrl_port;        /* Ctrl 普通 GPIO 端口 */
    rcu_periph_enum    ctrl_rcu;         /* Ctrl 端口时钟 */
    uint32_t           ctrl_pin;         /* Ctrl 引脚 */
    uint8_t            ctrl_active;      /* Ctrl 有效电平：1=高有效，0=低有效 */

    uint32_t           pwm_port;         /* PWM 复用引脚端口 */
    rcu_periph_enum    pwm_rcu;          /* PWM 端口时钟 */
    uint32_t           pwm_pin;          /* PWM 引脚 */
    uint32_t           pwm_remap;        /* 0=不需要 remap；否则填 GPIO_TIMERx_xxx_REMAP */
    uint16_t           timer_channel;    /* TIMER_CH_0 ~ TIMER_CH_3 */

    uint32_t           timer;            /* TIMERx 基地址 */
    rcu_periph_enum    timer_rcu;        /* 定时器时钟 */
    uint8_t            timer_bus;        /* 1=APB1，2=APB2；用于算定时器计数时钟 */
    uint32_t           default_freq_hz;  /* 首次 init 使用的频率 */
} pwm_hw_t;

static const pwm_hw_t s_pwm_hw[DRV_PWM_CH_MAX] =
{
    //水泵:PA0
    [DRV_PWM_CH_PUMP] =
    {
        .dev_name        = DRV_PWM_DEV_NAME_PUMP,
        .ctrl_port       = GPIOA,
        .ctrl_rcu        = RCU_GPIOA,
        .ctrl_pin        = GPIO_PIN_0,
        .ctrl_active     = 1U,

        .pwm_port        = GPIOA,
        .pwm_rcu         = RCU_GPIOA,
        .pwm_pin         = GPIO_PIN_1,
        .pwm_remap       = 0U,
        .timer_channel   = TIMER_CH_1,

        .timer           = TIMER1,
        .timer_rcu       = RCU_TIMER1,
        .timer_bus       = 1U,
        .default_freq_hz = DRV_PWM_DEFAULT_FREQ_HZ,
    },

    //风机:PB13
    [DRV_PWM_CH_FAN] =
    {
        .dev_name        = DRV_PWM_DEV_NAME_FAN,
        .ctrl_port       = GPIOB,
        .ctrl_rcu        = RCU_GPIOB,
        .ctrl_pin        = GPIO_PIN_13,
        .ctrl_active     = 1U,

        .pwm_port        = GPIOC,
        .pwm_rcu         = RCU_GPIOC,
        .pwm_pin         = GPIO_PIN_7,
        .pwm_remap       = GPIO_TIMER2_FULL_REMAP,
        .timer_channel   = TIMER_CH_1,

        .timer           = TIMER2,
        .timer_rcu       = RCU_TIMER2,
        .timer_bus       = 1U,
        .default_freq_hz = DRV_PWM_DEFAULT_FREQ_HZ,
    },
};



//设备实例
typedef struct
{
    struct rt_device        parent;         /* rt_device 框架对象（第一个成员） */
    const pwm_hw_t         *hw;             /* 指向硬件表中的本通道项 */
    drv_pwm_info_t          data;           /* 影子状态（频率/占空比/运行标志等） */
    struct rt_mutex         lock;           /* 保护 data 与安全时序，避免多线程并发操作 */
    rt_bool_t               hw_inited;      /* GPIO/定时器是否已初始化（open 时做一次） */
    rt_bool_t               start_pending;  /* 1=已上 24V，正在等待 10ms 延时后写目标占空比 */
    rt_uint32_t             start_seq;      /* 启动/取消序号：延时期间被 STOP/CLOSE 打断后不再误启动 */
    rt_uint8_t              start_duty;     /* 延时结束后生效的占空比 */
    rt_uint32_t             start_compare;  /* 延时结束后生效的 CCR */
} drv_pwm_dev_t;

static drv_pwm_dev_t s_pwm_dev[DRV_PWM_CH_MAX];
static rt_bool_t     s_pwm_inited = RT_FALSE;



//写 Ctrl 引脚,内部按 active 电平转换
static void pwm_ctrl_write(const pwm_hw_t *hw, uint8_t on)
{
    uint8_t level;

    level = (on != 0U) ? 1U : 0U;
    if (hw->ctrl_active == 0U)
    {
        level = (level != 0U) ? 0U : 1U;
    }

    gpio_bit_write(hw->ctrl_port, hw->ctrl_pin,
                   (level != 0U) ? SET : RESET);
}

//取某个定时器的实际计数时钟
static uint32_t pwm_timer_clock(const pwm_hw_t *hw)
{
    uint32_t pclk;
    uint32_t cfg0;
    uint32_t psc_field;
    uint32_t timer_clk;

    if (hw->timer_bus == 2U)
    {
        pclk = rcu_clock_freq_get(CK_APB2);
        cfg0 = RCU_CFG0;
        psc_field = (cfg0 & RCU_CFG0_APB2PSC) >> 11U;
    }
    else
    {
        pclk = rcu_clock_freq_get(CK_APB1);
        cfg0 = RCU_CFG0;
        psc_field = (cfg0 & RCU_CFG0_APB1PSC) >> 8U;
    }

    timer_clk = pclk;
    if (psc_field != 0U)
    {
        timer_clk = pclk * 2U;
    }

    return timer_clk;
}

//由目标频率反算
static int pwm_calc_timing(uint32_t timer_clk, uint32_t freq_hz,
                           uint16_t *psc, uint16_t *arr)
{
    uint32_t p;
    uint32_t a;
    uint64_t target_div;
    uint64_t denom;

    if (freq_hz == 0U || psc == NULL || arr == NULL)
    {
        return DRV_PWM_ERR_PARAM;
    }
    if (timer_clk == 0U)
    {
        return DRV_PWM_ERR_FREQ;
    }

    target_div = (uint64_t)freq_hz * (uint64_t)(PWM_TARGET_ARR + 1U);
    if (target_div == 0U)
    {
        return DRV_PWM_ERR_FREQ;
    }

    p = (uint32_t)((uint64_t)timer_clk / target_div);
    if (p == 0U)
    {
        p = 1U;
    }
    p = p - 1U;

    if (p > PWM_PSC_MAX)
    {
        return DRV_PWM_ERR_FREQ;
    }

    denom = (uint64_t)(p + 1U) * (uint64_t)freq_hz;
    if (denom == 0U)
    {
        return DRV_PWM_ERR_FREQ;
    }

    a = (uint32_t)((uint64_t)timer_clk / denom);
    if (a == 0U)
    {
        return DRV_PWM_ERR_FREQ;
    }
    a = a - 1U;

    /* 分辨率检查：ARR+1 至少 100 个计数，1% 才有 1 个计数 */
    if (a < PWM_MIN_ARR_FOR_1_PERCENT)
    {
        return DRV_PWM_ERR_FREQ;
    }
    if (a > PWM_ARR_MAX)
    {
        return DRV_PWM_ERR_FREQ;
    }

    *psc = (uint16_t)p;
    *arr = (uint16_t)a;
    return DRV_PWM_OK;
}

//由PSC/ARR反算实际频率
static uint32_t pwm_actual_freq(uint32_t timer_clk, uint16_t psc, uint16_t arr)
{
    uint64_t denom;

    denom = (uint64_t)(psc + 1U) * (uint64_t)(arr + 1U);
    if (denom == 0U)
    {
        return 0U;
    }

    return (uint32_t)((uint64_t)timer_clk / denom);
}

//占空比
static int pwm_duty_to_compare(uint32_t arr, uint8_t duty_percent, uint32_t *compare)
{
    uint32_t c;

    if (compare == NULL || duty_percent > DRV_PWM_DUTY_MAX)
    {
        return DRV_PWM_ERR_PARAM;
    }

    c = (uint32_t)(((uint64_t)(arr + 1U) * (uint64_t)duty_percent) / 100ULL);

    if (c > 0xFFFFU)
    {
        return DRV_PWM_ERR_PARAM;
    }

    *compare = c;
    return DRV_PWM_OK;
}

//重新初始化定时器基础计数单元
static void pwm_apply_timing(const pwm_hw_t *hw, uint16_t psc, uint16_t arr)
{
    timer_parameter_struct tp;

    timer_disable(hw->timer);

    timer_struct_para_init(&tp);
    tp.prescaler         = psc;
    tp.alignedmode       = TIMER_COUNTER_EDGE;
    tp.counterdirection  = TIMER_COUNTER_UP;
    tp.clockdivision     = TIMER_CKDIV_DIV1;
    tp.repetitioncounter = 0U;
    tp.period            = (uint32_t)arr;
    timer_init(hw->timer, &tp);

    timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, 0U);
    timer_auto_reload_shadow_enable(hw->timer);
}

//初始化单个通道的GPIO
static int pwm_hw_init_channel(const pwm_hw_t *hw, drv_pwm_info_t *data)
{
    uint32_t timer_clk;
    uint16_t psc;
    uint16_t arr;
    int ret;
    timer_parameter_struct tp;
    timer_oc_parameter_struct oc;

    timer_clk = pwm_timer_clock(hw);
    ret = pwm_calc_timing(timer_clk, hw->default_freq_hz, &psc, &arr);
    if (ret != DRV_PWM_OK)
    {
        return DRV_PWM_ERR_CONFIG;
    }

    /* ---- 1. Ctrl：先预置无效电平，再切输出 ---- */
    rcu_periph_clock_enable(hw->ctrl_rcu);
    pwm_ctrl_write(hw, 0U);
    gpio_init(hw->ctrl_port, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ, hw->ctrl_pin);
    pwm_ctrl_write(hw, 0U);

    /* ---- 2. PWM 引脚：时钟 + remap + 复用推挽 ---- */
    rcu_periph_clock_enable(hw->pwm_rcu);

    if (hw->pwm_remap != 0U)
    {
        /* GD32F30x 的 AFIO 时钟叫 RCU_AF，不叫 RCU_AFIO */
        rcu_periph_clock_enable(RCU_AF);
        gpio_pin_remap_config(hw->pwm_remap, ENABLE);
    }

    gpio_init(hw->pwm_port, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, hw->pwm_pin);

    /* ---- 3. 定时器基础计数单元 ---- */
    rcu_periph_clock_enable(hw->timer_rcu);
    timer_deinit(hw->timer);

    timer_struct_para_init(&tp);
    tp.prescaler         = psc;
    tp.alignedmode       = TIMER_COUNTER_EDGE;
    tp.counterdirection  = TIMER_COUNTER_UP;
    tp.clockdivision     = TIMER_CKDIV_DIV1;
    tp.repetitioncounter = 0U;
    tp.period            = (uint32_t)arr;
    timer_init(hw->timer, &tp);

    /* ---- 4. 通道输出：PWM0、高有效、空闲低 ---- */
    timer_channel_output_struct_para_init(&oc);
    oc.outputstate  = TIMER_CCX_ENABLE;
    oc.outputnstate = TIMER_CCXN_DISABLE;
    oc.ocpolarity   = TIMER_OC_POLARITY_HIGH;
    oc.ocnpolarity  = TIMER_OCN_POLARITY_HIGH;
    oc.ocidlestate  = TIMER_OC_IDLE_STATE_LOW;
    oc.ocnidlestate = TIMER_OCN_IDLE_STATE_LOW;

    timer_channel_output_config(hw->timer, hw->timer_channel, &oc);
    timer_channel_output_mode_config(hw->timer, hw->timer_channel,
                                     TIMER_OC_MODE_PWM0);
    timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, 0U);

    /* 故意关闭 CCR 影子寄存器：
     *  - 开启影子时写 CCR 只是写预装载，要等下一个更新事件才生效；
     *  - stop() 是“写 CCR=0 -> 立刻关定时器 -> 切 24V”，0 还没装载的话定时器
     *    停了就再也不会更新，输出可能保留旧占空比高电平；
     *  - start() 也会在 24V 上电前写 0%，同样可能被旧影子值覆盖。
     * 关影子后 CCR 写入立即生效，换取“上电/断电时 PWM 一定是 0%”的安全性。 */
    timer_channel_output_shadow_config(hw->timer, hw->timer_channel,
                                       TIMER_OC_SHADOW_DISABLE);
    timer_auto_reload_shadow_enable(hw->timer);

    timer_disable(hw->timer);

    /* ---- 5. 影子数据 ---- */
    data->prescaler    = psc;
    data->period       = (uint32_t)arr;
    data->compare      = 0U;
    data->freq_hz      = pwm_actual_freq(timer_clk, psc, arr);
    data->duty_percent = 0U;
    data->power_on     = 0U;
    data->running      = 0U;
    data->switch_count = 0U;

    return DRV_PWM_OK;
}

static int pwm_table_check(void)
{
    uint32_t i;
    uint32_t j;

    for (i = 0U; i < (uint32_t)DRV_PWM_CH_MAX; i++)
    {
        if (s_pwm_hw[i].dev_name == NULL || s_pwm_hw[i].dev_name[0] == '\0')
        {
            return DRV_PWM_ERR_CONFIG;
        }
        if (s_pwm_hw[i].ctrl_port == 0U || s_pwm_hw[i].pwm_port == 0U)
        {
            return DRV_PWM_ERR_CONFIG;
        }
        if (s_pwm_hw[i].ctrl_pin == 0U || s_pwm_hw[i].pwm_pin == 0U)
        {
            return DRV_PWM_ERR_CONFIG;
        }
        if (s_pwm_hw[i].ctrl_active > 1U)
        {
            return DRV_PWM_ERR_CONFIG;
        }
        if (s_pwm_hw[i].default_freq_hz == 0U)
        {
            return DRV_PWM_ERR_CONFIG;
        }
        if (s_pwm_hw[i].timer_channel > TIMER_CH_3)
        {
            return DRV_PWM_ERR_CONFIG;
        }
        if (s_pwm_hw[i].timer == 0U || s_pwm_hw[i].timer_rcu == 0U)
        {
            return DRV_PWM_ERR_CONFIG;
        }

        /* 同一路里 Ctrl 和 PWM 不能是同一个物理引脚 */
        if ((s_pwm_hw[i].ctrl_port == s_pwm_hw[i].pwm_port) &&
            (s_pwm_hw[i].ctrl_pin == s_pwm_hw[i].pwm_pin))
        {
            return DRV_PWM_ERR_CONFIG;
        }

        for (j = i + 1U; j < (uint32_t)DRV_PWM_CH_MAX; j++)
        {
            /* 任意两个通道的 Ctrl/PWM 四个引脚都不能撞 */
            if ((s_pwm_hw[i].ctrl_port == s_pwm_hw[j].ctrl_port) &&
                (s_pwm_hw[i].ctrl_pin == s_pwm_hw[j].ctrl_pin))
            {
                return DRV_PWM_ERR_CONFIG;
            }
            if ((s_pwm_hw[i].ctrl_port == s_pwm_hw[j].pwm_port) &&
                (s_pwm_hw[i].ctrl_pin == s_pwm_hw[j].pwm_pin))
            {
                return DRV_PWM_ERR_CONFIG;
            }
            if ((s_pwm_hw[i].pwm_port == s_pwm_hw[j].ctrl_port) &&
                (s_pwm_hw[i].pwm_pin == s_pwm_hw[j].ctrl_pin))
            {
                return DRV_PWM_ERR_CONFIG;
            }
            if ((s_pwm_hw[i].pwm_port == s_pwm_hw[j].pwm_port) &&
                (s_pwm_hw[i].pwm_pin == s_pwm_hw[j].pwm_pin))
            {
                return DRV_PWM_ERR_CONFIG;
            }

            /* 当前实现“一个通道独占一个定时器”：同一定时器频率无法独立设置，
             * 而且后初始化会 timer_deinit() 掉前一个通道，这里直接拒绝。 */
            if (s_pwm_hw[i].timer == s_pwm_hw[j].timer)
            {
                return DRV_PWM_ERR_CONFIG;
            }
        }
    }

    return DRV_PWM_OK;
}

//设置频率
static int pwm_do_set_freq(drv_pwm_dev_t *d, rt_uint32_t freq_hz)
{
    const pwm_hw_t *hw = d->hw;
    drv_pwm_info_t *data = &d->data;
    uint32_t timer_clk;
    uint16_t psc;
    uint16_t arr;
    uint32_t compare;
    uint8_t was_running;
    int ret;

    if (freq_hz == 0U)
    {
        return DRV_PWM_ERR_PARAM;
    }

    timer_clk = pwm_timer_clock(hw);

    ret = pwm_calc_timing(timer_clk, freq_hz, &psc, &arr);
    if (ret != DRV_PWM_OK)
    {
        return DRV_PWM_ERR_FREQ;
    }

    /* 先按新 ARR 算当前占空比的 CCR，算不出来就不动硬件 */
    ret = pwm_duty_to_compare((uint32_t)arr, data->duty_percent, &compare);
    if (ret != DRV_PWM_OK)
    {
        return DRV_PWM_ERR_PARAM;
    }

    was_running = data->running;

    /* 重配期间定时器关闭；Ctrl 保持原状态（运行中 24V 不断） */
    timer_disable(hw->timer);
    pwm_apply_timing(hw, psc, arr);

    data->prescaler = psc;
    data->period    = (uint32_t)arr;
    data->freq_hz   = pwm_actual_freq(timer_clk, psc, arr);

    if (was_running != 0U)
    {
        data->compare = compare;
        timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, compare);
        timer_enable(hw->timer);
    }
    else
    {
        data->compare = 0U;
        timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, 0U);
    }

    return DRV_PWM_OK;
}

//设置占空比
static int pwm_do_set_duty(drv_pwm_dev_t *d, rt_uint8_t duty_percent)
{
    const pwm_hw_t *hw = d->hw;
    drv_pwm_info_t *data = &d->data;
    uint32_t compare;
    int ret;

    if (duty_percent > DRV_PWM_DUTY_MAX)
    {
        return DRV_PWM_ERR_PARAM;
    }

    ret = pwm_duty_to_compare(data->period, duty_percent, &compare);
    if (ret != DRV_PWM_OK)
    {
        return DRV_PWM_ERR_PARAM;
    }

    data->duty_percent = duty_percent;

    if (data->running != 0U)
    {
        data->compare = compare;
        timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, compare);
    }
    else
    {
        /* 未运行时保持 0%，只记住目标占空比，START 时再写入 */
        data->compare = 0U;
        timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, 0U);
    }

    return DRV_PWM_OK;
}

//启动通道
//启动准备：调用者必须已持有 d->lock。
//已运行时只更新频率/占空比并置 already_running；未运行时完成上电+0%输出，
//把待生效占空比记到 start_* 字段，由调用者先释放锁、延时 10ms 后再调 pwm_start_finish()。
static int pwm_start_begin(drv_pwm_dev_t *d, rt_uint32_t freq_hz,
                           rt_uint8_t duty_percent,
                           rt_bool_t *already_running,
                           rt_uint32_t *seq_out)
{
    const pwm_hw_t *hw = d->hw;
    drv_pwm_info_t *data = &d->data;
    rt_uint32_t target_freq;
    uint32_t compare;
    int ret;

    if ((already_running == RT_NULL) || (seq_out == RT_NULL))
    {
        return DRV_PWM_ERR_PARAM;
    }
    *already_running = RT_FALSE;
    *seq_out = 0U;

    if (duty_percent > DRV_PWM_DUTY_MAX)
    {
        return DRV_PWM_ERR_PARAM;
    }

    target_freq = (freq_hz == 0U) ? data->freq_hz : freq_hz;
    if (target_freq == 0U)
    {
        return DRV_PWM_ERR_PARAM;
    }

    /* 运行中：只更新频率/占空比，不重新切 24V，也不需要延时 */
    if (data->running != 0U)
    {
        if (target_freq != data->freq_hz)
        {
            ret = pwm_do_set_freq(d, target_freq);
            if (ret != DRV_PWM_OK)
            {
                return ret;
            }
        }
        *already_running = RT_TRUE;
        return pwm_do_set_duty(d, duty_percent);
    }

    /* 未运行：先把频率准备好（此时定时器关闭、Ctrl 低，安全） */
    if (target_freq != data->freq_hz)
    {
        ret = pwm_do_set_freq(d, target_freq);
        if (ret != DRV_PWM_OK)
        {
            return ret;
        }
    }

    ret = pwm_duty_to_compare(data->period, duty_percent, &compare);
    if (ret != DRV_PWM_OK)
    {
        return DRV_PWM_ERR_PARAM;
    }

    /* ---- 关键时序：先 0%，再给 24V，等 10ms，最后写目标占空比 ---- */
    timer_disable(hw->timer);
    timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, 0U);

    pwm_ctrl_write(hw, 1U);
    data->power_on = 1U;

    timer_enable(hw->timer);

    /* 延时期间保持 0% 输出，GET_INFO 看到的 running=0；
     * START 的第二次调用会覆盖这里的待生效值并让旧序号失效。 */
    data->duty_percent = 0U;
    data->compare      = 0U;
    data->running      = 0U;
    d->start_pending   = RT_TRUE;
    d->start_duty      = duty_percent;
    d->start_compare   = compare;
    d->start_seq++;
    *seq_out = d->start_seq;

    return DRV_PWM_OK;
}

//启动收尾：调用者已重新持有 d->lock。序号不匹配说明延时期间被 STOP/CLOSE/SET_POWER 取消。
static rt_bool_t pwm_start_finish(drv_pwm_dev_t *d, rt_uint32_t seq)
{
    const pwm_hw_t *hw = d->hw;

    if ((d->start_pending == RT_FALSE) || (d->start_seq != seq))
    {
        return RT_FALSE;
    }

    timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, d->start_compare);

    d->data.duty_percent = d->start_duty;
    d->data.compare      = d->start_compare;
    d->data.running      = 1U;
    d->data.switch_count++;
    d->start_pending     = RT_FALSE;

    return RT_TRUE;
}

//停止通道
static int pwm_do_stop(drv_pwm_dev_t *d)
{
    const pwm_hw_t *hw = d->hw;
    drv_pwm_info_t *data = &d->data;

    /* 若正处于 START 的 10ms 上电延时时，让这次延时收尾失效 */
    d->start_pending = RT_FALSE;
    d->start_seq++;

    /* 顺序反了会在 24V 还带电时留下不确定的 PWM 电平 */
    timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, 0U);
    timer_disable(hw->timer);
    pwm_ctrl_write(hw, 0U);

    if (data->running != 0U || data->power_on != 0U)
    {
        data->switch_count++;
    }

    data->compare      = 0U;
    data->duty_percent = 0U;
    data->power_on     = 0U;
    data->running      = 0U;

    return DRV_PWM_OK;
}

// 只控24V通断
static int pwm_do_set_power(drv_pwm_dev_t *d, rt_uint8_t on)
{
    const pwm_hw_t *hw = d->hw;
    drv_pwm_info_t *data = &d->data;

    /* 若正处于 START 的 10ms 上电延时时，使这次延时收尾失效 */
    d->start_pending = RT_FALSE;
    d->start_seq++;

    timer_channel_output_pulse_value_config(hw->timer, hw->timer_channel, 0U);
    timer_disable(hw->timer);
    data->compare      = 0U;
    data->duty_percent = 0U;
    data->running      = 0U;

    if (on != 0U)
    {
        if (data->power_on == 0U)
        {
            pwm_ctrl_write(hw, 1U);
            data->power_on = 1U;
            data->switch_count++;
        }
    }
    else
    {
        if (data->power_on != 0U)
        {
            pwm_ctrl_write(hw, 0U);
            data->power_on = 0U;
            data->switch_count++;
        }
    }

    return DRV_PWM_OK;
}

//open
static rt_err_t pwm_open(rt_device_t dev, rt_uint16_t oflag)
{
    drv_pwm_dev_t *d = (drv_pwm_dev_t *)dev;
    rt_err_t result = RT_EOK;

    (void)oflag;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    if (!d->hw_inited)
    {
        if (pwm_hw_init_channel(d->hw, &d->data) == DRV_PWM_OK)
        {
            d->hw_inited = RT_TRUE;
        }
        else
        {
            LOG_E("%s hw init failed", d->hw->dev_name);
            result = -RT_EIO;
        }
    }

    rt_mutex_release(&d->lock);
    return result;
}

//close
static rt_err_t pwm_close(rt_device_t dev)
{
    drv_pwm_dev_t *d = (drv_pwm_dev_t *)dev;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);
    if (d->hw_inited)
    {
        (void)pwm_do_stop(d);
    }
    rt_mutex_release(&d->lock);

    return RT_EOK;
}

//read
static rt_ssize_t pwm_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    drv_pwm_dev_t *d = (drv_pwm_dev_t *)dev;

    (void)pos;

    if (buffer == RT_NULL || size != sizeof(drv_pwm_info_t))
    {
        return 0;
    }

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);
    *(drv_pwm_info_t *)buffer = d->data;
    rt_mutex_release(&d->lock);

    return (rt_ssize_t)size;
}

//write
static rt_ssize_t pwm_write(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size)
{
    drv_pwm_dev_t *d = (drv_pwm_dev_t *)dev;
    rt_uint8_t duty;
    int ret;

    (void)pos;

    if (buffer == RT_NULL || size != sizeof(rt_uint8_t))
    {
        return 0;
    }

    duty = *(const rt_uint8_t *)buffer;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);
    if (!d->hw_inited)
    {
        rt_mutex_release(&d->lock);
        return 0;                       /* 没 open 过，硬件还没初始化 */
    }
    if (d->start_pending != RT_FALSE)
    {
        rt_mutex_release(&d->lock);
        return 0;                       /* 正在 START 的 10ms 上电延时中，暂不接受写占空比 */
    }
    ret = pwm_do_set_duty(d, duty);
    rt_mutex_release(&d->lock);

    return (ret == DRV_PWM_OK) ? (rt_ssize_t)size : 0;
}

//control
static rt_err_t pwm_control(rt_device_t dev, int cmd, void *args)
{
    drv_pwm_dev_t *d = (drv_pwm_dev_t *)dev;
    rt_err_t result = RT_EOK;
    int ret;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    if (!d->hw_inited)
    {
        rt_mutex_release(&d->lock);
        return -RT_EIO;                 /* 先 rt_device_open() 再做 control */
    }

    switch (cmd)
    {
    case DRV_PWM_CMD_SET_FREQ:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        if (d->start_pending != RT_FALSE)
        {
            result = -RT_EBUSY;
            break;
        }
        ret = pwm_do_set_freq(d, *(const rt_uint32_t *)args);
        result = (ret == DRV_PWM_OK) ? RT_EOK : -RT_EINVAL;
        break;

    case DRV_PWM_CMD_GET_FREQ:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        *(rt_uint32_t *)args = d->data.freq_hz;
        break;

    case DRV_PWM_CMD_START:
    {
        const drv_pwm_start_arg_t *arg = (const drv_pwm_start_arg_t *)args;
        rt_bool_t already_running = RT_FALSE;
        rt_uint32_t seq = 0U;

        if (arg == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }

        ret = pwm_start_begin(d, arg->freq_hz, arg->duty_percent,
                              &already_running, &seq);
        if (ret != DRV_PWM_OK)
        {
            result = -RT_EINVAL;
            break;
        }
        if (already_running == RT_TRUE)
        {
            result = RT_EOK;
            break;
        }

        /* 24V 上电后等待 10ms 再给目标占空比：
         * 必须先释放互斥锁再延时，避免持锁睡眠把其它调用者一起拖住。 */
        rt_mutex_release(&d->lock);
        rt_thread_mdelay((rt_int32_t)DRV_PWM_POWER_ON_DELAY_MS);
        rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

        if (!d->hw_inited)
        {
            result = -RT_EIO;
            break;
        }
        result = (pwm_start_finish(d, seq) == RT_TRUE) ? RT_EOK : -RT_EBUSY;
        break;
    }

    case DRV_PWM_CMD_STOP:
        (void)pwm_do_stop(d);
        break;

    case DRV_PWM_CMD_SET_POWER:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        ret = pwm_do_set_power(d, (*(const rt_uint32_t *)args != 0U) ? 1U : 0U);
        result = (ret == DRV_PWM_OK) ? RT_EOK : -RT_EINVAL;
        break;

    case DRV_PWM_CMD_GET_INFO:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        *(drv_pwm_info_t *)args = d->data;
        break;

    default:
        result = -RT_ENOSYS;
        break;
    }

    rt_mutex_release(&d->lock);
    return result;
}

//所有PWM设备共用这一张只读操作表
static const struct rt_device_ops pwm_dev_ops =
{
    .init    = RT_NULL,     /* 硬件初始化放 open：find 到但没 open 时不碰引脚 */
    .open    = pwm_open,
    .close   = pwm_close,
    .read    = pwm_read,
    .write   = pwm_write,
    .control = pwm_control,
};

//初始化
int drv_pwm_init(void)
{
    uint32_t i;
    int ret;
    rt_err_t rr;

    if (s_pwm_inited)
    {
        return RT_EOK;
    }

    ret = pwm_table_check();
    if (ret != DRV_PWM_OK)
    {
        LOG_E("pwm hw table check failed");
        return -RT_ERROR;
    }

    rt_memset(s_pwm_dev, 0, sizeof(s_pwm_dev));

    for (i = 0U; i < (uint32_t)DRV_PWM_CH_MAX; i++)
    {
        drv_pwm_dev_t *d = &s_pwm_dev[i];

        d->hw        = &s_pwm_hw[i];
        d->hw_inited = RT_FALSE;

        /* 每个设备一把互斥锁，初始化好之后不会再 detach */
        if (rt_mutex_init(&d->lock, s_pwm_hw[i].dev_name, RT_IPC_FLAG_PRIO) != RT_EOK)
        {
            LOG_E("mutex init failed: %s", s_pwm_hw[i].dev_name);
            return -RT_ERROR;
        }

        /* 填 rt_device 公共字段：类型、ops 表、私有数据指针 */
        d->parent.type      = RT_Device_Class_Miscellaneous;
        d->parent.ops       = &pwm_dev_ops;
        d->parent.user_data = d;

        rr = rt_device_register(&d->parent, s_pwm_hw[i].dev_name,
                                RT_DEVICE_FLAG_RDWR);
        if (rr != RT_EOK)
        {
            LOG_E("register %s failed: %d", s_pwm_hw[i].dev_name, rr);
            rt_mutex_detach(&d->lock);
            return -RT_ERROR;
        }

        LOG_I("%s registered", s_pwm_hw[i].dev_name);
    }

    s_pwm_inited = RT_TRUE;
    return RT_EOK;
}

//故障/急停
void drv_pwm_all_off(void)
{
    uint32_t i;

    if (!s_pwm_inited)
    {
        return;
    }

    for (i = 0U; i < (uint32_t)DRV_PWM_CH_MAX; i++)
    {
        drv_pwm_dev_t *d = &s_pwm_dev[i];

        rt_mutex_take(&d->lock, RT_WAITING_FOREVER);
        if (d->hw_inited)
        {
            (void)pwm_do_stop(d);
        }
        rt_mutex_release(&d->lock);
    }
}
