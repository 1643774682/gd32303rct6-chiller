#include "drv_flow.h"

#include <rtdevice.h>
#include <board.h>

#ifndef RT_USING_DEVICE_OPS
#error "drv_flow requires RT_USING_DEVICE_OPS enabled in rtconfig.h"
#endif

#define DBG_TAG    "drv_flow"
#define DBG_LVL    DBG_INFO
#include <rtdbg.h>

/* 硬件描述表：引脚在运行时由 GET_PIN() 生成，避免静态初始化常量问题 */
typedef struct
{
    const char *name;                       /* 诊断名 */
    float       pulse_per_lpm;              /* K 系数：1L/min 对应脉冲频率 */
    rt_int16_t  default_threshold_lpm;      /* 默认低流量阈值 */
} flow_hw_t;

static const flow_hw_t s_flow_hw[DRV_FLOW_CH_MAX] =
{
    [DRV_FLOW_CH_1] =
    {
        .name                  = "flow1_sl1",
        .pulse_per_lpm         = DRV_FLOW_PULSE_PER_LPM,
        .default_threshold_lpm = DRV_FLOW_DEFAULT_THRESHOLD_LPM,
    },
    [DRV_FLOW_CH_2] =
    {
        .name                  = "flow2_sl2",
        .pulse_per_lpm         = DRV_FLOW_PULSE_PER_LPM,
        .default_threshold_lpm = DRV_FLOW_DEFAULT_THRESHOLD_LPM,
    },
};

/* 单设备实例 */
typedef struct
{
    struct rt_device    parent;             /* rt_device 框架对象（第一个成员） */
    struct rt_mutex     lock;               /* 保护 open/close/read/control */
    volatile rt_bool_t  hw_inited;          /* 引脚/中断是否已配置 */
    volatile rt_bool_t  running;            /* 1=1s 计算定时器与外部中断正在工作 */
} drv_flow_dev_t;

static drv_flow_dev_t    s_flow_dev;
static drv_flow_data_t   s_flow_data;

/* 中断里累加的脉冲计数（volatile 防止编译器缓存） */
static volatile rt_uint32_t s_pulse_count[DRV_FLOW_CH_MAX];
static volatile rt_uint32_t s_total_pulses[DRV_FLOW_CH_MAX];

/* 5 点滑动平均窗口 */
static float    s_filter_buf[DRV_FLOW_CH_MAX][DRV_FLOW_FILTER_SIZE];
static rt_uint8_t s_filter_idx[DRV_FLOW_CH_MAX];
static rt_uint8_t s_filter_inited[DRV_FLOW_CH_MAX];

/* 1s 周期软定时器：回调在 timer 线程执行，只做很短的乘除/滑动平均 */
static struct rt_timer s_calc_timer;

/* 驱动是否已注册 */
static rt_bool_t s_flow_driver_inited = RT_FALSE;

/* 取通道对应的 PIN 框架引脚编号（宏不能直接放进静态初始化，所以在函数里算） */
static rt_base_t flow_pin_get(drv_flow_channel_t ch)
{
    switch (ch)
    {
    case DRV_FLOW_CH_1:
        return GET_PIN(B, 4);       /* SL1 / EXTI4 */
    case DRV_FLOW_CH_2:
        return GET_PIN(B, 5);       /* SL2 / EXTI5_9 */
    default:
        return -1;
    }
}

/* 逻辑通道 -> 硬件 EXTI 线（与裸机 driver_flow.c 的 flow_hw_t 表一致） */
static exti_line_enum flow_exti_line_get(drv_flow_channel_t ch)
{
    switch (ch)
    {
    case DRV_FLOW_CH_1:
        return EXTI_4;              /* PB4 */
    case DRV_FLOW_CH_2:
        return EXTI_5;              /* PB5 */
    default:
        return (exti_line_enum)0;
    }
}

/* 硬件表检查 */
static int flow_table_check(void)
{
    rt_uint32_t i;
    rt_uint32_t j;
    rt_base_t pin_i;

    for (i = 0U; i < DRV_FLOW_CHANNEL_COUNT; i++)
    {
        if (s_flow_hw[i].name == RT_NULL)
        {
            return -RT_EIO;
        }
        if (s_flow_hw[i].pulse_per_lpm <= 0.0f)
        {
            return -RT_EIO;
        }
        if ((s_flow_hw[i].default_threshold_lpm < 0) ||
            (s_flow_hw[i].default_threshold_lpm > DRV_FLOW_THRESHOLD_MAX_LPM))
        {
            return -RT_EIO;
        }

        pin_i = flow_pin_get((drv_flow_channel_t)i);
        if (pin_i < 0)
        {
            return -RT_EIO;
        }

        /* 两个通道不能占用同一个 GPIO 引脚（与裸机 flow_table_check 一致） */
        for (j = i + 1U; j < DRV_FLOW_CHANNEL_COUNT; j++)
        {
            if (pin_i == flow_pin_get((drv_flow_channel_t)j))
            {
                return -RT_EIO;
            }
        }
    }

    return RT_EOK;
}

/* 清空某通道的滑动平均窗口（调用者需已关中断） */
static void flow_filter_reset_locked(rt_uint8_t ch)
{
    rt_memset(s_filter_buf[ch], 0, sizeof(s_filter_buf[ch]));
    s_filter_idx[ch]    = 0U;
    s_filter_inited[ch] = 0U;
}

/* 对新值做 5 点滑动平均（调用者需已关中断） */
static float flow_filter_apply_locked(rt_uint8_t ch, float new_val)
{
    rt_uint8_t i;
    float sum;

    if (s_filter_inited[ch] == 0U)
    {
        /* 首次进入用当前值填满整个窗口，避免冷启动从 0 缓慢爬升 */
        for (i = 0U; i < DRV_FLOW_FILTER_SIZE; i++)
        {
            s_filter_buf[ch][i] = new_val;
        }
        s_filter_inited[ch] = 1U;
    }

    s_filter_buf[ch][s_filter_idx[ch]] = new_val;
    s_filter_idx[ch] = (rt_uint8_t)((s_filter_idx[ch] + 1U) % DRV_FLOW_FILTER_SIZE);

    sum = 0.0f;
    for (i = 0U; i < DRV_FLOW_FILTER_SIZE; i++)
    {
        sum += s_filter_buf[ch][i];
    }

    return sum / (float)DRV_FLOW_FILTER_SIZE;
}

/* 首次初始化全部通道数据 */
static void flow_init_data(void)
{
    rt_uint32_t i;
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    rt_memset(&s_flow_data, 0, sizeof(s_flow_data));
    for (i = 0U; i < DRV_FLOW_CHANNEL_COUNT; i++)
    {
        s_pulse_count[i]  = 0U;
        s_total_pulses[i] = 0U;
        flow_filter_reset_locked((rt_uint8_t)i);

        s_flow_data.channel[i].rate_lpm        = 0.0f;
        s_flow_data.channel[i].freq_hz         = 0.0f;
        s_flow_data.channel[i].pulse_per_lpm   = s_flow_hw[i].pulse_per_lpm;
        s_flow_data.channel[i].judge_threshold = s_flow_hw[i].default_threshold_lpm;
        s_flow_data.channel[i].is_low          = 1U;
        s_flow_data.channel[i].pulse_count     = 0U;
        s_flow_data.channel[i].total_pulses    = 0U;
        s_flow_data.channel[i].sensor_ok       = 1U;
        s_flow_data.channel[i].initialized     = 1U;
        s_flow_data.channel[i].calc_count      = 0U;
    }
    rt_hw_interrupt_enable(level);
}

/* 重新 open 时清运行期数据，但保留用户设置过的阈值/K 系数 */
static void flow_reset_runtime(void)
{
    rt_uint32_t i;
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    for (i = 0U; i < DRV_FLOW_CHANNEL_COUNT; i++)
    {
        s_pulse_count[i]  = 0U;
        s_total_pulses[i] = 0U;
        flow_filter_reset_locked((rt_uint8_t)i);

        s_flow_data.channel[i].rate_lpm    = 0.0f;
        s_flow_data.channel[i].freq_hz     = 0.0f;
        s_flow_data.channel[i].is_low      = 1U;
        s_flow_data.channel[i].pulse_count = 0U;
        s_flow_data.channel[i].total_pulses = 0U;
        s_flow_data.channel[i].calc_count  = 0U;
    }
    rt_hw_interrupt_enable(level);
}

/* 脉冲计数回调：由 drv_gpio.c 的 EXTI IRQHandler 调用（已在中断上下文） */
static void flow_pin_irq_cb(void *args)
{
    rt_uint32_t ch = (rt_uint32_t)(rt_ubase_t)args;

    if (ch < DRV_FLOW_CHANNEL_COUNT)
    {
        s_pulse_count[ch]++;
        s_total_pulses[ch]++;
    }
}

/*
 * 补配 EXTI 线（工作绕过共享 PIN 驱动在 GD32F30x 上的一个缺陷）
 *
 * 共享 libraries/gd32_drivers/drv_gpio.c 中：
 *   - GD32_PIN() 在 GD32F30x 分支只初始化 6 个字段，pin_index.exit_line 恒为 0；
 *   - gd32_pin_irq_enable() 随后执行 exti_init(index->exit_line, ...)，
 *     实际等于 exti_init(0, ...)，不会打开 PB4/PB5 对应的 EXTI4/EXTI5；
 *   - 但 PIN 框架已经正确完成了回调表注册、EXTI 源选择（GPIOB）和 NVIC 使能。
 *
 * 因此这里在 rt_pin_irq_enable() 之后，按裸机 driver_flow.c 的配置
 * 把真正的 EXTI 线重新配成下降沿中断并清挂起标志。
 * 不修改官方共享 drv_gpio.c，也不自己定义 EXTI4/EXTI5_9_IRQHandler。
 */
static void flow_exti_line_config(drv_flow_channel_t ch)
{
    exti_line_enum line = flow_exti_line_get(ch);

    if ((rt_uint32_t)line == 0U)
    {
        return;
    }

    exti_interrupt_flag_clear(line);
    exti_init(line, EXTI_INTERRUPT, EXTI_TRIG_FALLING);
    exti_interrupt_flag_clear(line);
}

/* 关闭通道对应的 NVIC 和 EXTI 线，并清掉可能挂起的标志 */
static rt_err_t flow_irq_disable_channel(drv_flow_channel_t ch)
{
    rt_base_t pin = flow_pin_get(ch);
    exti_line_enum line = flow_exti_line_get(ch);
    rt_err_t rr;

    rr = rt_pin_irq_enable(pin, PIN_IRQ_DISABLE);
    if ((rt_uint32_t)line != 0U)
    {
        exti_interrupt_disable(line);
        exti_interrupt_flag_clear(line);
    }

    return rr;
}

/* 使能通道对应的 NVIC 和 EXTI 线；PIN 框架负责回调表/源选择/NVIC，EXTI 在这里补配 */
static rt_err_t flow_irq_enable_channel(drv_flow_channel_t ch)
{
    rt_base_t pin = flow_pin_get(ch);
    rt_err_t rr;

    rr = rt_pin_irq_enable(pin, PIN_IRQ_ENABLE);
    if (rr != RT_EOK)
    {
        return rr;
    }

    flow_exti_line_config(ch);
    return RT_EOK;
}

/* 单通道 1s 计算（调用者需已关中断） */
static void flow_calc_channel_locked(rt_uint8_t ch)
{
    const flow_hw_t *hw;
    drv_flow_channel_data_t *data;
    rt_uint32_t snap;
    rt_uint32_t total;
    float raw_lpm;

    hw   = &s_flow_hw[ch];
    data = &s_flow_data.channel[ch];

    /* 取走这一秒的脉冲快照并清零，下一次计算就是下一个 1s 窗口 */
    snap  = s_pulse_count[ch];
    s_pulse_count[ch] = 0U;
    total = s_total_pulses[ch];

    data->pulse_count  = snap;
    data->total_pulses = total;
    data->freq_hz      = (float)snap;

    if (snap == 0U)
    {
        raw_lpm = 0.0f;
    }
    else
    {
        raw_lpm = (float)snap / hw->pulse_per_lpm;
    }

    data->rate_lpm = flow_filter_apply_locked(ch, raw_lpm);
    data->is_low   = (data->rate_lpm < (float)data->judge_threshold) ? 1U : 0U;
    data->calc_count++;
}

/* 全部通道执行一次 1s 计算 */
static void flow_calc_all(void)
{
    rt_uint32_t i;
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    for (i = 0U; i < DRV_FLOW_CHANNEL_COUNT; i++)
    {
        flow_calc_channel_locked((rt_uint8_t)i);
    }
    rt_hw_interrupt_enable(level);
}

/* 1s 软定时器超时回调（timer 线程上下文） */
static void flow_calc_timeout(void *parameter)
{
    (void)parameter;

    if (s_flow_dev.running && s_flow_dev.hw_inited)
    {
        flow_calc_all();
    }
}

/* 初始化失败时的清理：关中断 + 解除回调绑定 */
static void flow_irq_cleanup_channels(rt_uint32_t count)
{
    while (count > 0U)
    {
        count--;
        (void)flow_irq_disable_channel((drv_flow_channel_t)count);
        (void)rt_pin_detach_irq(flow_pin_get((drv_flow_channel_t)count));
    }
}

/* 配置 PB4/PB5 为下降沿中断输入（走 PIN 框架 + 补配 EXTI 线） */
static int flow_hw_init(void)
{
    rt_uint32_t i;
    rt_err_t rr;

    /* PB4 复位后是 JTAG NJTRST：开 AFIO 时钟并做 SWJ 重映射
     * GPIO_SWJ_SWDPENABLE_REMAP = 关闭 JTAG、保留 SWD，释放 PA15/PB3/PB4 */
    rcu_periph_clock_enable(RCU_AF);
    gpio_pin_remap_config(GPIO_SWJ_SWDPENABLE_REMAP, ENABLE);

    flow_init_data();

    for (i = 0U; i < DRV_FLOW_CHANNEL_COUNT; i++)
    {
        rt_base_t pin = flow_pin_get((drv_flow_channel_t)i);

        /* PIN_MODE_INPUT 在 GD32F30x 上对应 GPIO_MODE_IN_FLOATING，
         * 与裸机一致（外部已有 10k 下拉，不能开内部上拉） */
        rt_pin_mode(pin, PIN_MODE_INPUT);

        rr = rt_pin_attach_irq(pin, PIN_IRQ_MODE_FALLING,
                               flow_pin_irq_cb, (void *)(rt_ubase_t)i);
        if (rr != RT_EOK)
        {
            LOG_E("%s attach irq failed: %d", s_flow_hw[i].name, rr);
            flow_irq_cleanup_channels(i);
            return -RT_EIO;
        }

        rr = flow_irq_enable_channel((drv_flow_channel_t)i);
        if (rr != RT_EOK)
        {
            LOG_E("%s enable irq failed: %d", s_flow_hw[i].name, rr);
            flow_irq_cleanup_channels(i + 1U);
            return -RT_EIO;
        }
    }

    s_flow_dev.hw_inited = RT_TRUE;
    return RT_EOK;
}

/* 打开/关闭两路外部中断（close 后重新 open 时复用） */
static rt_err_t flow_irq_set(rt_uint8_t enabled)
{
    rt_uint32_t i;
    rt_err_t rr;

    if (enabled == PIN_IRQ_ENABLE)
    {
        for (i = 0U; i < DRV_FLOW_CHANNEL_COUNT; i++)
        {
            rr = flow_irq_enable_channel((drv_flow_channel_t)i);
            if (rr != RT_EOK)
            {
                while (i > 0U)
                {
                    i--;
                    (void)flow_irq_disable_channel((drv_flow_channel_t)i);
                }
                return rr;
            }
        }
    }
    else
    {
        for (i = 0U; i < DRV_FLOW_CHANNEL_COUNT; i++)
        {
            rr = flow_irq_disable_channel((drv_flow_channel_t)i);
            if (rr != RT_EOK)
            {
                return rr;
            }
        }
    }

    return RT_EOK;
}

/* ==================== rt_device 接口 ==================== */

static rt_err_t flow_open(rt_device_t dev, rt_uint16_t oflag)
{
    drv_flow_dev_t *d = (drv_flow_dev_t *)dev;
    rt_err_t rr;
    rt_base_t level;

    (void)oflag;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    if (!d->hw_inited)
    {
        rr = (rt_err_t)flow_hw_init();
        if (rr != RT_EOK)
        {
            rt_mutex_release(&d->lock);
            return rr;
        }
    }
    else
    {
        /* 重新打开：清运行期数据并重新使能中断 */
        flow_reset_runtime();
        rr = flow_irq_set(PIN_IRQ_ENABLE);
        if (rr != RT_EOK)
        {
            rt_mutex_release(&d->lock);
            return rr;
        }
    }

    level = rt_hw_interrupt_disable();
    d->running = RT_TRUE;
    rt_hw_interrupt_enable(level);

    rr = rt_timer_start(&s_calc_timer);
    if (rr != RT_EOK)
    {
        level = rt_hw_interrupt_disable();
        d->running = RT_FALSE;
        rt_hw_interrupt_enable(level);
        (void)flow_irq_set(PIN_IRQ_DISABLE);
        rt_mutex_release(&d->lock);
        return rr;
    }

    rt_mutex_release(&d->lock);
    return RT_EOK;
}

static rt_err_t flow_close(rt_device_t dev)
{
    drv_flow_dev_t *d = (drv_flow_dev_t *)dev;
    rt_base_t level;
    rt_uint32_t i;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    level = rt_hw_interrupt_disable();
    d->running = RT_FALSE;
    rt_hw_interrupt_enable(level);

    (void)rt_timer_stop(&s_calc_timer);
    (void)flow_irq_set(PIN_IRQ_DISABLE);

    level = rt_hw_interrupt_disable();
    for (i = 0U; i < DRV_FLOW_CHANNEL_COUNT; i++)
    {
        s_pulse_count[i] = 0U;
    }
    rt_hw_interrupt_enable(level);

    rt_mutex_release(&d->lock);
    return RT_EOK;
}

static rt_ssize_t flow_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    drv_flow_dev_t *d = (drv_flow_dev_t *)dev;
    rt_base_t level;

    (void)pos;

    if (buffer == RT_NULL || size < sizeof(drv_flow_data_t))
    {
        return 0;
    }

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);
    level = rt_hw_interrupt_disable();
    rt_memcpy(buffer, &s_flow_data, sizeof(drv_flow_data_t));
    rt_hw_interrupt_enable(level);
    rt_mutex_release(&d->lock);

    return (rt_ssize_t)sizeof(drv_flow_data_t);
}

static rt_err_t flow_control(rt_device_t dev, int cmd, void *args)
{
    drv_flow_dev_t *d = (drv_flow_dev_t *)dev;
    rt_err_t result = RT_EOK;
    rt_base_t level;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    if (!d->hw_inited)
    {
        rt_mutex_release(&d->lock);
        return -RT_EIO;                 /* 先 rt_device_open() 再 control */
    }

    switch (cmd)
    {
    case DRV_FLOW_CMD_GET_DATA:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        level = rt_hw_interrupt_disable();
        rt_memcpy(args, &s_flow_data, sizeof(drv_flow_data_t));
        rt_hw_interrupt_enable(level);
        break;

    case DRV_FLOW_CMD_GET_CHANNEL:
    {
        drv_flow_get_arg_t *arg = (drv_flow_get_arg_t *)args;

        if (arg == RT_NULL || arg->out == RT_NULL ||
            (rt_uint32_t)arg->ch >= DRV_FLOW_CHANNEL_COUNT)
        {
            result = -RT_EINVAL;
            break;
        }
        level = rt_hw_interrupt_disable();
        *(arg->out) = s_flow_data.channel[arg->ch];
        rt_hw_interrupt_enable(level);
        break;
    }

    case DRV_FLOW_CMD_SET_THRESHOLD:
    {
        drv_flow_threshold_arg_t *arg = (drv_flow_threshold_arg_t *)args;

        if (arg == RT_NULL || (rt_uint32_t)arg->ch >= DRV_FLOW_CHANNEL_COUNT ||
            arg->lpm < 0 || arg->lpm > DRV_FLOW_THRESHOLD_MAX_LPM)
        {
            result = -RT_EINVAL;
            break;
        }
        level = rt_hw_interrupt_disable();
        s_flow_data.channel[arg->ch].judge_threshold = arg->lpm;
        s_flow_data.channel[arg->ch].is_low =
            (s_flow_data.channel[arg->ch].rate_lpm < (float)arg->lpm) ? 1U : 0U;
        rt_hw_interrupt_enable(level);
        break;
    }

    case DRV_FLOW_CMD_RESET_FILTER:
    {
        drv_flow_ch_arg_t *arg = (drv_flow_ch_arg_t *)args;

        if (arg == RT_NULL || (rt_uint32_t)arg->ch >= DRV_FLOW_CHANNEL_COUNT)
        {
            result = -RT_EINVAL;
            break;
        }
        level = rt_hw_interrupt_disable();
        flow_filter_reset_locked((rt_uint8_t)arg->ch);
        rt_hw_interrupt_enable(level);
        break;
    }

    case DRV_FLOW_CMD_GET_TOTAL_PULSES:
    {
        drv_flow_pulse_arg_t *arg = (drv_flow_pulse_arg_t *)args;

        if (arg == RT_NULL || arg->total == RT_NULL ||
            (rt_uint32_t)arg->ch >= DRV_FLOW_CHANNEL_COUNT)
        {
            result = -RT_EINVAL;
            break;
        }
        level = rt_hw_interrupt_disable();
        *(arg->total) = s_total_pulses[arg->ch];
        rt_hw_interrupt_enable(level);
        break;
    }

    default:
        result = -RT_ENOSYS;
        break;
    }

    rt_mutex_release(&d->lock);
    return result;
}

static const struct rt_device_ops flow_dev_ops =
{
    .init    = RT_NULL,
    .open    = flow_open,
    .close   = flow_close,
    .read    = flow_read,
    .write   = RT_NULL,
    .control = flow_control,
};

/* ==================== 注册入口 ==================== */

int drv_flow_init(void)
{
    rt_err_t rr;

    if (s_flow_driver_inited)
    {
        return RT_EOK;
    }

    if (flow_table_check() != RT_EOK)
    {
        LOG_E("flow hw table check failed");
        return -RT_EIO;
    }

    rt_memset(&s_flow_dev, 0, sizeof(s_flow_dev));

    if (rt_mutex_init(&s_flow_dev.lock, DRV_FLOW_DEV_NAME, RT_IPC_FLAG_PRIO) != RT_EOK)
    {
        LOG_E("mutex init failed");
        return -RT_ERROR;
    }

    s_flow_dev.parent.type      = RT_Device_Class_Miscellaneous;
    s_flow_dev.parent.ops       = &flow_dev_ops;
    s_flow_dev.parent.user_data = &s_flow_dev;

    rr = rt_device_register(&s_flow_dev.parent, DRV_FLOW_DEV_NAME, RT_DEVICE_FLAG_RDWR);
    if (rr != RT_EOK)
    {
        LOG_E("register %s failed: %d", DRV_FLOW_DEV_NAME, rr);
        rt_mutex_detach(&s_flow_dev.lock);
        return -RT_ERROR;
    }

    /* 1s 周期软定时器：open 时 start、close 时 stop，回调在 timer 线程执行 */
    rt_timer_init(&s_calc_timer,
                  "flow_calc",
                  flow_calc_timeout,
                  RT_NULL,
                  rt_tick_from_millisecond(DRV_FLOW_CALC_PERIOD_MS),
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);

    s_flow_driver_inited = RT_TRUE;
    LOG_I("%s registered", DRV_FLOW_DEV_NAME);
    return RT_EOK;
}