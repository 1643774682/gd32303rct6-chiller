#include "drv_adc.h"

#include <rtdevice.h>
#include <board.h>
#include <math.h>

#ifndef RT_USING_DEVICE_OPS
#error "drv_adc requires RT_USING_DEVICE_OPS enabled in rtconfig.h"
#endif

#define DBG_TAG    "drv_adc"
#define DBG_LVL    DBG_INFO
#include <rtdbg.h>

/* ==================== 底层硬件常量 ==================== */

/* ADC 实际通道：PC3 = ADC0_IN13 */
#define ADC_TEMP_ADC_CHANNEL            ADC_CHANNEL_13
/* ADC 采样时间取最大周期，配合 5.1k 分压源阻抗 */
#define ADC_TEMP_SAMPLE_TIME            ADC_SAMPLETIME_239POINT5

/* 窗口里的无效样本用 0xFFFF 标记（合法 ADC 值最大 4095） */
#define ADC_RAW_INVALID                 ((rt_uint16_t)0xFFFFU)

/* ADC 中断抢占优先级：UART3(Modbus) 是 0，ADC 让一级 */
#define ADC_IRQ_PRE_PRIO                (1U)

/* 初始化时等 ADC 上电稳定的忙等次数（120MHz 下约 3~5ms） */
#define ADC_STAB_DELAY_LOOP             (100000U)

/* 4051 地址线 A0 硬件反相（Y 地址 bit0 取反后再写引脚） */
#define ADC_MUX_A0_INVERTED             (1U)

/* 逻辑通道 -> 4051 Y 地址映射表 */
static const rt_uint8_t s_y_to_ch[8] =
{
    [0] = (rt_uint8_t)DRV_ADC_CH_EXHAUST,       /* Y0 = 排气 */
    [1] = (rt_uint8_t)DRV_ADC_CH_INLET,         /* Y1 = 进水 */
    [2] = (rt_uint8_t)DRV_ADC_CH_AFTER_VALVE,   /* Y2 = 阀后 */
    [3] = (rt_uint8_t)DRV_ADC_CH_BEFORE_VALVE,  /* Y3 = 阀前 */
    [4] = (rt_uint8_t)DRV_ADC_CH_RETURN,        /* Y4 = 回气 */
    [5] = (rt_uint8_t)DRV_ADC_CH_OUTLET,        /* Y5 = 出水 */
    [6] = (rt_uint8_t)DRV_ADC_CH_RESERVED,      /* Y6 = 预留 */
    [7] = (rt_uint8_t)DRV_ADC_CH_ENV,           /* Y7 = 环境 */
};

/* 单通道滤波状态 */
typedef struct
{
    volatile rt_uint16_t raw_buf[DRV_ADC_TEMP_WIN]; /* 原始值窗口，ADC_RAW_INVALID=无效样本 */
    volatile rt_uint16_t count;                     /* 已存样本数；满 32 后不再写入，等算法取走 */
    rt_uint8_t  raw_invalid_streak;                 /* raw 连续无效计数（中断里更新，判故障） */
    volatile rt_uint8_t raw_fault;                  /* 1=中断已判定该路故障；由算法统一落 valid_mask */
    rt_uint8_t  win_fail_streak;                    /* 窗口连续换算失败计数（算法里更新） */
    rt_uint8_t  has_last;                           /* 是否已有上次输出值（首次不做限幅） */
    float       last_c;                             /* 上次输出摄氏值（限幅基准） */
} adc_temp_chan_t;

/* 单 ADC 设备实例 */
typedef struct
{
    struct rt_device    parent;                     /* rt_device 框架对象（必须是第一个成员） */
    struct rt_mutex     lock;                       /* 保护 open/close/read/control 并发 */
    volatile rt_bool_t  hw_inited;                  /* 1=GPIO/ADC0 已配置 */
    volatile rt_bool_t  running;                    /* 1=正在采样（ADC 扫描软定时器已启动） */
} drv_adc_dev_t;

static drv_adc_dev_t s_adc_dev;

/* ADC 扫描软定时器：每 5ms 发起一次 ADC 规则通道软件转换。
 * 只使用 RT-Thread 系统 tick 和 timer 线程，不占用 TIMER7 等硬件定时器。 */
static struct rt_timer s_adc_scan_timer;

/* 1=已经发出软件触发，正在等 EOC 中断取走结果。
 * 防止 EOC 中断被更高优先级中断/临界区延迟时，软定时器重复触发覆盖上一次数据。 */
static volatile rt_bool_t s_adc_conv_pending = RT_FALSE;

/* 通道滤波状态与对外结果 */
static adc_temp_chan_t    s_chan[DRV_ADC_CH_MAX];
static drv_adc_data_t     s_adc_data;

/* 当前 4051 扫描地址（0~7） */
static volatile rt_uint8_t s_scan_addr;

/* 内部温度算法线程（静态创建，禁止动态分配） */
#define DRV_ADC_THREAD_STACK_SIZE       (1024U)
#define DRV_ADC_THREAD_PRIO             (15U)
#define DRV_ADC_THREAD_TICK             (10U)
#define DRV_ADC_SERVICE_PERIOD_MS       (10U)     /* 与原 app_sensor_tick_10ms 周期一致 */

rt_align(RT_ALIGN_SIZE) static rt_uint8_t s_adc_thread_stack[DRV_ADC_THREAD_STACK_SIZE];
static struct rt_thread s_adc_thread;

/* 驱动是否已注册 */
static rt_bool_t s_adc_driver_inited = RT_FALSE;

/* 各通道单次最大变化率（摄氏度） */
static const float s_max_step_c[DRV_ADC_CH_MAX] =
{
    2.0f,   /* 排气 */
    2.0f,   /* 回气 */
    2.0f,   /* 阀前 */
    2.0f,   /* 阀后 */
    2.8f,   /* 进水 */
    2.8f,   /* 出水 */
    1.0f,   /* 环境 */
    2.0f,   /* 预留 */
};

/* ==================== 硬件访问 ==================== */

/* 把 4051 切到指定 Y 地址。
 * A0=PC13 硬件反相，所以写引脚前先异或 1。
 * 本函数会在 ADC EOC 中断里调用，直接写寄存器，减少函数调用层数。 */
static void adc_mux_select(rt_uint8_t y_addr)
{
    rt_uint8_t hw_addr = (rt_uint8_t)(y_addr ^ ADC_MUX_A0_INVERTED);

    gpio_bit_write(GPIOC, GPIO_PIN_13, ((hw_addr & 0x01U) != 0U) ? SET : RESET); /* A0 = bit0 */
    gpio_bit_write(GPIOC, GPIO_PIN_14, ((hw_addr & 0x02U) != 0U) ? SET : RESET); /* A1 = bit1 */
    gpio_bit_write(GPIOC, GPIO_PIN_15, ((hw_addr & 0x04U) != 0U) ? SET : RESET); /* A2 = bit2 */
}

/* 临时忙等（等 ADC 上电稳定用） */
static void adc_delay_loop(rt_uint32_t cnt)
{
    volatile rt_uint32_t i;

    for (i = 0U; i < cnt; i++)
    {
        __NOP();
    }
}

/* 按逻辑通道选择 NTC 的标称阻值 R0 */
static rt_uint32_t adc_ntc_r0_for_channel(rt_uint8_t ch)
{
    return (ch == (rt_uint8_t)DRV_ADC_CH_EXHAUST)
               ? (rt_uint32_t)DRV_ADC_NTC_R0_OHM_EXHAUST
               : (rt_uint32_t)DRV_ADC_NTC_R0_OHM;
}

/* 原始 ADC 值 → 温度×100（单位：华氏度），算法与旧裸机版本一致 */
static rt_int32_t adc_ntc_to_fx100(rt_uint16_t adc_val, rt_uint32_t r0_ohm)
{
    rt_uint32_t voltage_mv;
    float r_ntc;
    float ratio;
    float ln_ratio;
    float inv_t;
    float t_k;
    float temp_f;
    rt_int32_t fx100;

    if ((adc_val >= DRV_ADC_RAW_SHORT_MIN) || (adc_val <= DRV_ADC_RAW_OPEN_MAX))
    {
        return DRV_ADC_NTC_INVALID;
    }

    voltage_mv = ((rt_uint32_t)adc_val * DRV_ADC_VREF_MV) / 4095U;
    if ((voltage_mv == 0U) || (voltage_mv >= DRV_ADC_VREF_MV))
    {
        return DRV_ADC_NTC_INVALID;
    }

    r_ntc = ((float)DRV_ADC_REF_RESISTOR_OHM * (float)(DRV_ADC_VREF_MV - voltage_mv)) /
            (float)voltage_mv;
    if ((r_ntc <= 0.0f) || (r_ntc > 1000000.0f))
    {
        return DRV_ADC_NTC_INVALID;
    }

    ratio    = r_ntc / (float)r0_ohm;
    ln_ratio = logf(ratio);
    inv_t    = (1.0f / DRV_ADC_NTC_T0_K) + (ln_ratio / (float)DRV_ADC_NTC_B_VALUE);
    t_k      = 1.0f / inv_t;

    temp_f = (t_k - 273.15f) * 1.8f + 32.0f;
    fx100  = (rt_int32_t)(temp_f * 100.0f + ((temp_f >= 0.0f) ? 0.5f : -0.5f));

    if ((fx100 < -4000) || (fx100 > 30200))
    {
        return DRV_ADC_NTC_INVALID;
    }

    return fx100;
}

/* 插入排序（窗口只有 32 点，插入排序足够且不占额外栈/堆） */
static void adc_isort_u16(rt_uint16_t *a, rt_uint16_t n)
{
    rt_uint16_t i;
    rt_uint16_t j;
    rt_uint16_t key;

    for (i = 1U; i < n; i++)
    {
        key = a[i];
        j = i;
        while ((j > 0U) && (a[j - 1U] > key))
        {
            a[j] = a[j - 1U];
            j--;
        }
        a[j] = key;
    }
}

/* 窗口截尾均值（raw 域）：剔除 0xFFFF 无效样本，首尾各裁 4 个后求平均 */
static rt_uint16_t adc_trimmed_mean_raw(const rt_uint16_t *win, rt_uint16_t n, rt_uint8_t *ok)
{
    rt_uint16_t sorted[DRV_ADC_TEMP_WIN];
    rt_uint16_t n_valid = 0U;
    rt_uint16_t trim;
    rt_uint16_t kept = 0U;
    rt_uint32_t sum = 0U;
    rt_uint16_t i;

    for (i = 0U; i < n; i++)
    {
        if (win[i] != ADC_RAW_INVALID)
        {
            sorted[n_valid++] = win[i];
        }
    }

    /* 有效样本不足一半直接判本窗口失败 */
    if (n_valid < (rt_uint16_t)(n / 2U + 1U))
    {
        *ok = 0U;
        return 0U;
    }

    adc_isort_u16(sorted, n_valid);

    trim = (rt_uint16_t)DRV_ADC_TEMP_TRIM;
    if (n_valid <= (rt_uint16_t)(2U * trim + 2U))
    {
        trim = 0U;
    }

    for (i = trim; i < (rt_uint16_t)(n_valid - trim); i++)
    {
        sum += sorted[i];
        kept++;
    }

    *ok = 1U;
    return (rt_uint16_t)(sum / kept);
}

/* 单步变化率限幅（抑制偶发跳变） */
static float adc_slew_limit(float new_c, float last_c, float max_step)
{
    float d = new_c - last_c;

    if (d > max_step)
    {
        return last_c + max_step;
    }
    if (d < -max_step)
    {
        return last_c - max_step;
    }
    return new_c;
}

/* 复位所有通道的窗口与故障状态（open/reopen 时调用） */
static void adc_reset_channels(void)
{
    rt_uint32_t ch;

    rt_memset(s_chan, 0, sizeof(s_chan));
    for (ch = 0U; ch < (rt_uint32_t)DRV_ADC_CH_MAX; ch++)
    {
        s_chan[ch].last_c = 25.0f;
    }
}

/* 配置 4051、PC3 模拟输入、ADC0 与 NVIC。
 * 注意：ADC 规则通道采用“软件触发”模式，不再配置/启动 TIMER7；
 * 由 s_adc_scan_timer 每 5ms 调用 adc_software_trigger_enable() 触发一次单次转换。 */
static int adc_hw_init(void)
{
    /* 1. 清空数据与通道状态 */
    rt_memset(&s_adc_data, 0, sizeof(s_adc_data));
    adc_reset_channels();
    s_scan_addr = 0U;
    s_adc_conv_pending = RT_FALSE;

    for (rt_uint32_t ch = 0U; ch < (rt_uint32_t)DRV_ADC_CH_MAX; ch++)
    {
        s_adc_data.temp.temp_c[ch]   = 25.0f;
        s_adc_data.temp.temp_f[ch]   = 77.0f;
        s_adc_data.temp.raw_x100[ch] = 7700;
    }
    s_adc_data.adj.mode    = DRV_ADC_TEMP_ADJ_NONE;
    s_adc_data.adj.value_c = 0.0f;

    /* 2. 时钟：只需要 GPIOC 与 ADC0，TIMER7 时钟不再开启 */
    rcu_periph_clock_enable(RCU_GPIOC);
    rcu_periph_clock_enable(RCU_ADC0);
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV12);

    /* 3. PC3 模拟输入；PC13/PC14/PC15 做 4051 地址线，先写 0 再切推挽 */
    gpio_init(GPIOC, GPIO_MODE_AIN, GPIO_OSPEED_50MHZ, GPIO_PIN_3);
    gpio_bit_reset(GPIOC, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    gpio_init(GPIOC, GPIO_MODE_OUT_PP, GPIO_OSPEED_2MHZ,
              GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
    adc_mux_select(s_scan_addr);

    /* 4. ADC0 规则通道：单次、非扫描、12 位右对齐、软件触发
     * 注意：GD32F30x 标准库里软件触发对应的宏是 ADC0_1_2_EXTTRIG_REGULAR_NONE，
     * 该宏注释就是 software trigger；外部触发使能位仍要保持 ENABLE，
     * 之后由 adc_software_trigger_enable() 写 SWRCST 启动转换。 */
    adc_deinit(ADC0);
    adc_mode_config(ADC_MODE_FREE);
    adc_special_function_config(ADC0, ADC_SCAN_MODE, DISABLE);
    adc_special_function_config(ADC0, ADC_CONTINUOUS_MODE, DISABLE);
    adc_data_alignment_config(ADC0, ADC_DATAALIGN_RIGHT);
    adc_resolution_config(ADC0, ADC_RESOLUTION_12B);
    adc_channel_length_config(ADC0, ADC_REGULAR_CHANNEL, 1);
    adc_regular_channel_config(ADC0, 0, ADC_TEMP_ADC_CHANNEL, ADC_TEMP_SAMPLE_TIME);

    adc_external_trigger_config(ADC0, ADC_REGULAR_CHANNEL, ENABLE);
    adc_external_trigger_source_config(ADC0, ADC_REGULAR_CHANNEL,
                                       ADC0_1_2_EXTTRIG_REGULAR_NONE);

    adc_enable(ADC0);
    adc_delay_loop(ADC_STAB_DELAY_LOOP);
    adc_calibration_enable(ADC0);

    adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOC);
    adc_interrupt_enable(ADC0, ADC_INT_EOC);
    nvic_irq_enable(ADC0_1_IRQn, ADC_IRQ_PRE_PRIO, 0U);

    return RT_EOK;
}

/* ==================== 软定时扫描、中断与温度算法 ==================== */

/* ADC 扫描软定时器回调（timer 线程上下文，每 DRV_ADC_SCAN_PERIOD_MS=5ms 一次）
 * 只负责发一次规则通道软件触发，真正的读值/4051 切换仍由 EOC 中断完成：
 *   1. 上一次转换结果还没被 EOC 中断取走时跳过一次，避免覆盖 RDATA；
 *   2. 单次转换约 25us，5ms 间隔足够 4051 切换后模拟电压建立稳定；
 *   3. 不占用 TIMER7 等硬件定时器，只消耗 RT-Thread 系统 tick + timer 线程。 */
static void adc_scan_timer_timeout(void *parameter)
{
    rt_base_t level;

    (void)parameter;

    level = rt_hw_interrupt_disable();
    if (!s_adc_dev.running || !s_adc_dev.hw_inited || s_adc_conv_pending)
    {
        rt_hw_interrupt_enable(level);
        return;
    }
    s_adc_conv_pending = RT_TRUE;
    rt_hw_interrupt_enable(level);

    adc_software_trigger_enable(ADC0, ADC_REGULAR_CHANNEL);
}

/* ADC0/ADC1 转换完成中断：读值 → 写入当前逻辑通道窗口 → 切下一路 4051 */
void ADC0_1_IRQHandler(void)
{
    rt_uint16_t adc_val;
    rt_uint8_t  addr;
    rt_uint8_t  ch;
    adc_temp_chan_t *pc;

    rt_interrupt_enter();

    if (adc_interrupt_flag_get(ADC0, ADC_INT_FLAG_EOC) == RESET)
    {
        rt_interrupt_leave();
        return;
    }

    adc_val = adc_regular_data_read(ADC0);
    adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOC);

    addr = s_scan_addr;
    ch   = s_y_to_ch[addr & 0x07U];
    pc   = &s_chan[ch];

    if (pc->count < (rt_uint16_t)DRV_ADC_TEMP_WIN)
    {
        if ((adc_val >= DRV_ADC_RAW_SHORT_MIN) || (adc_val <= DRV_ADC_RAW_OPEN_MAX))
        {
            pc->raw_buf[pc->count] = ADC_RAW_INVALID; /* 无效样本标记，剔除用 */
        }
        else
        {
            pc->raw_buf[pc->count] = adc_val;
        }
        pc->count++;
    }

    /* 连续 8 个 raw 无效 → 立即置 raw_fault（约 320ms 一轮扫描） */
    if ((adc_val >= DRV_ADC_RAW_SHORT_MIN) || (adc_val <= DRV_ADC_RAW_OPEN_MAX))
    {
        if (pc->raw_invalid_streak < 255U)
        {
            pc->raw_invalid_streak++;
        }
        if (pc->raw_invalid_streak >= DRV_ADC_INVALID_RAW_LATCH)
        {
            pc->raw_fault = 1U;
        }
    }
    else
    {
        pc->raw_invalid_streak = 0U;
    }

    s_adc_data.raw[ch] = adc_val;
    s_adc_data.sample_count++;

    s_scan_addr = (rt_uint8_t)((addr + 1U) & 0x07U);
    adc_mux_select(s_scan_addr);

    /* 本次结果已取走，允许 5ms 软定时器发下一次软件触发 */
    s_adc_conv_pending = RT_FALSE;

    rt_interrupt_leave();
}

/* 单通道滤波 + NTC 换算 + 补偿 + 限幅，运行在温度算法线程上下文 */
static void adc_service_channel(rt_uint8_t ch, drv_adc_temp_adj_t adj_mode, float adj_val)
{
    adc_temp_chan_t *pc = &s_chan[ch];
    rt_uint16_t win[DRV_ADC_TEMP_WIN];
    rt_uint8_t  ok = 0U;
    rt_uint16_t avg_raw;
    rt_int32_t  fx100;
    float       temp_f;
    float       temp_c;
    rt_uint16_t i;
    rt_base_t   level;

    /* 中断已经判过 raw 故障：清 valid 位，并把窗口/限幅状态复位 */
    if (pc->raw_fault != 0U)
    {
        level = rt_hw_interrupt_disable();
        s_adc_data.temp.valid_mask &= (rt_uint8_t)(~(1U << ch));
        pc->count    = 0U;
        pc->raw_fault = 0U;
        pc->has_last = 0U;
        rt_hw_interrupt_enable(level);
        return;
    }

    if (pc->count < (rt_uint16_t)DRV_ADC_TEMP_WIN)
    {
        return;
    }

    /* count 满 32 后 ISR 不会再写 raw_buf，可直接拷贝；
     * 拷完再关中断清 count，交还给 ISR 采下一轮。 */
    for (i = 0U; i < (rt_uint16_t)DRV_ADC_TEMP_WIN; i++)
    {
        win[i] = pc->raw_buf[i];
    }
    level = rt_hw_interrupt_disable();
    pc->count = 0U;
    rt_hw_interrupt_enable(level);

    avg_raw = adc_trimmed_mean_raw(win, (rt_uint16_t)DRV_ADC_TEMP_WIN, &ok);
    if (ok == 0U)
    {
        if (pc->win_fail_streak < 255U)
        {
            pc->win_fail_streak++;
        }
        if (pc->win_fail_streak >= DRV_ADC_INVALID_WIN_LATCH)
        {
            level = rt_hw_interrupt_disable();
            s_adc_data.temp.valid_mask &= (rt_uint8_t)(~(1U << ch));
            rt_hw_interrupt_enable(level);
        }
        return;
    }

    fx100 = adc_ntc_to_fx100(avg_raw, adc_ntc_r0_for_channel(ch));
    if (fx100 == DRV_ADC_NTC_INVALID)
    {
        if (pc->win_fail_streak < 255U)
        {
            pc->win_fail_streak++;
        }
        if (pc->win_fail_streak >= DRV_ADC_INVALID_WIN_LATCH)
        {
            level = rt_hw_interrupt_disable();
            s_adc_data.temp.valid_mask &= (rt_uint8_t)(~(1U << ch));
            rt_hw_interrupt_enable(level);
        }
        return;
    }

    pc->win_fail_streak = 0U;

    temp_f = (float)fx100 / 100.0f;
    temp_c = (temp_f - 32.0f) / 1.8f;

    /* P12 补偿口径统一为摄氏度：在摄氏结果上加，避免原来加在华氏上
     * 导致 1℃ 补偿实际只有 1℉≈0.556℃ 的问题。 */
    if ((adj_mode == DRV_ADC_TEMP_ADJ_UP) || (adj_mode == DRV_ADC_TEMP_ADJ_DOWN))
    {
        temp_c += adj_val;
    }

    if (pc->has_last != 0U)
    {
        temp_c = adc_slew_limit(temp_c, pc->last_c, s_max_step_c[ch]);
    }
    else
    {
        if ((temp_c > 150.0f) || (temp_c < -40.0f))
        {
            temp_c = 25.0f;
        }
        pc->has_last = 1U;
    }

    if (temp_c > 150.0f)
    {
        temp_c = 150.0f;
    }
    else if (temp_c < -40.0f)
    {
        temp_c = -40.0f;
    }

    pc->last_c = temp_c;

    /* 写对外结果前再检查一次 raw_fault：算法跑的过程中中断可能已把该路判故障 */
    level = rt_hw_interrupt_disable();
    if (pc->raw_fault != 0U)
    {
        s_adc_data.temp.valid_mask &= (rt_uint8_t)(~(1U << ch));
        rt_hw_interrupt_enable(level);
        return;
    }

    s_adc_data.temp.raw_x100[ch] = fx100;
    s_adc_data.temp.temp_c[ch]   = temp_c;
    s_adc_data.temp.temp_f[ch]   = temp_c * 1.8f + 32.0f;
    s_adc_data.temp.valid_mask  |= (rt_uint8_t)(1U << ch);
    rt_hw_interrupt_enable(level);
}

/* 温度算法服务：对 8 路各检查一次窗口 */
static void adc_service_all(void)
{
    drv_adc_temp_adj_t adj_mode;
    float adj_val;
    rt_base_t level;
    rt_uint32_t ch;

    /* 补偿配置可能在 control 里被改，先做一份快照 */
    level = rt_hw_interrupt_disable();
    adj_mode = s_adc_data.adj.mode;
    adj_val  = s_adc_data.adj.value_c;
    rt_hw_interrupt_enable(level);

    for (ch = 0U; ch < (rt_uint32_t)DRV_ADC_CH_MAX; ch++)
    {
        adc_service_channel((rt_uint8_t)ch, adj_mode, adj_val);
    }
}

/* 内部温度算法线程：每 10ms 检查一次窗口，避免把 logf 运算塞进软定时器线程 */
static void adc_service_thread_entry(void *parameter)
{
    (void)parameter;

    while (1)
    {
        rt_thread_mdelay((rt_int32_t)DRV_ADC_SERVICE_PERIOD_MS);

        /* 和 control(SERVICE) 串行：两者都可能调用 adc_service_all，
         * 同一通道窗口不能被两个上下文同时消费。 */
        rt_mutex_take(&s_adc_dev.lock, RT_WAITING_FOREVER);
        if (s_adc_dev.running)
        {
            adc_service_all();
        }
        rt_mutex_release(&s_adc_dev.lock);
    }
}

/* ==================== rt_device 接口 ==================== */

static rt_err_t adc_open(rt_device_t dev, rt_uint16_t oflag)
{
    drv_adc_dev_t *d = (drv_adc_dev_t *)dev;
    rt_base_t level;
    rt_err_t rr;

    (void)oflag;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    if (!d->hw_inited)
    {
        if (adc_hw_init() != RT_EOK)
        {
            rt_mutex_release(&d->lock);
            return -RT_EIO;
        }
        d->hw_inited = RT_TRUE;
    }
    else
    {
        /* 重新 open：清掉上次关闭遗留的半窗口/故障状态，
         * 同时清掉对外有效位与温度缓存，窗口重新攒满前不输出旧数据。 */
        rt_uint32_t ch;

        adc_reset_channels();
        level = rt_hw_interrupt_disable();
        s_adc_data.temp.valid_mask = 0U;
        for (ch = 0U; ch < (rt_uint32_t)DRV_ADC_CH_MAX; ch++)
        {
            s_adc_data.temp.temp_c[ch]   = 25.0f;
            s_adc_data.temp.temp_f[ch]   = 77.0f;
            s_adc_data.temp.raw_x100[ch] = 7700;
        }
        rt_hw_interrupt_enable(level);
    }

    /* 从 Y0 重新开始扫描；清 EOC 标志和挂起标志，再开 EOC 中断、启动 5ms 扫描软定时器 */
    adc_interrupt_disable(ADC0, ADC_INT_EOC);
    s_scan_addr = 0U;
    adc_mux_select(s_scan_addr);
    adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOC);

    level = rt_hw_interrupt_disable();
    s_adc_conv_pending = RT_FALSE;
    d->running = RT_TRUE;
    rt_hw_interrupt_enable(level);

    adc_interrupt_enable(ADC0, ADC_INT_EOC);

    rr = rt_timer_start(&s_adc_scan_timer);
    if (rr != RT_EOK)
    {
        level = rt_hw_interrupt_disable();
        d->running = RT_FALSE;
        s_adc_conv_pending = RT_FALSE;
        rt_hw_interrupt_enable(level);
        adc_interrupt_disable(ADC0, ADC_INT_EOC);
        adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOC);
        LOG_E("start adc_scan timer failed: %d", rr);
        rt_mutex_release(&d->lock);
        return rr;
    }

    rt_mutex_release(&d->lock);
    return RT_EOK;
}

static rt_err_t adc_close(rt_device_t dev)
{
    drv_adc_dev_t *d = (drv_adc_dev_t *)dev;
    rt_base_t level;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    level = rt_hw_interrupt_disable();
    d->running = RT_FALSE;
    rt_hw_interrupt_enable(level);

    (void)rt_timer_stop(&s_adc_scan_timer);
    adc_interrupt_disable(ADC0, ADC_INT_EOC);
    adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOC);

    level = rt_hw_interrupt_disable();
    s_adc_conv_pending = RT_FALSE;
    rt_hw_interrupt_enable(level);

    rt_mutex_release(&d->lock);
    return RT_EOK;
}

static rt_ssize_t adc_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    drv_adc_dev_t *d = (drv_adc_dev_t *)dev;
    rt_base_t level;

    (void)pos;

    if (buffer == RT_NULL || size < sizeof(drv_adc_data_t))
    {
        return 0;
    }

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);
    level = rt_hw_interrupt_disable();
    rt_memcpy(buffer, &s_adc_data, sizeof(drv_adc_data_t));
    rt_hw_interrupt_enable(level);
    rt_mutex_release(&d->lock);

    return (rt_ssize_t)sizeof(drv_adc_data_t);
}

static rt_err_t adc_control(rt_device_t dev, int cmd, void *args)
{
    drv_adc_dev_t *d = (drv_adc_dev_t *)dev;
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
    case DRV_ADC_CMD_GET_DATA:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        level = rt_hw_interrupt_disable();
        rt_memcpy(args, &s_adc_data, sizeof(drv_adc_data_t));
        rt_hw_interrupt_enable(level);
        break;

    case DRV_ADC_CMD_GET_CHANNEL:
    {
        drv_adc_channel_value_t *cv = (drv_adc_channel_value_t *)args;

        if (cv == RT_NULL || (rt_uint32_t)cv->ch >= (rt_uint32_t)DRV_ADC_CH_MAX)
        {
            result = -RT_EINVAL;
            break;
        }
        level = rt_hw_interrupt_disable();
        cv->raw      = s_adc_data.raw[cv->ch];
        cv->raw_x100 = s_adc_data.temp.raw_x100[cv->ch];
        cv->temp_c   = s_adc_data.temp.temp_c[cv->ch];
        cv->temp_f   = s_adc_data.temp.temp_f[cv->ch];
        cv->valid    = (rt_uint8_t)((s_adc_data.temp.valid_mask >> (rt_uint32_t)cv->ch) & 0x01U);
        rt_hw_interrupt_enable(level);
        break;
    }

    case DRV_ADC_CMD_SET_TEMP_ADJ:
    {
        const drv_adc_temp_adj_cmd_t *adj = (const drv_adc_temp_adj_cmd_t *)args;

        if (adj == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        switch (adj->mode)
        {
        case DRV_ADC_TEMP_ADJ_NONE:
        case DRV_ADC_TEMP_ADJ_UP:
        case DRV_ADC_TEMP_ADJ_DOWN:
            level = rt_hw_interrupt_disable();
            s_adc_data.adj.mode    = adj->mode;
            s_adc_data.adj.value_c = adj->value_c;
            rt_hw_interrupt_enable(level);
            break;
        default:
            result = -RT_EINVAL;
            break;
        }
        break;
    }

    case DRV_ADC_CMD_SERVICE:
        /* 调试/测试用；正常由内部线程每 10ms 自动执行 */
        adc_service_all();
        break;

    default:
        result = -RT_ENOSYS;
        break;
    }

    rt_mutex_release(&d->lock);
    return result;
}

/* ADC 设备操作表：init 为空，硬件初始化放在第一次 open */
static const struct rt_device_ops adc_dev_ops =
{
    .init    = RT_NULL,
    .open    = adc_open,
    .close   = adc_close,
    .read    = adc_read,
    .write   = RT_NULL,
    .control = adc_control,
};

/* ==================== 注册入口 ==================== */

int drv_adc_init(void)
{
    rt_err_t rr;

    if (s_adc_driver_inited)
    {
        return RT_EOK;
    }

    rt_memset(&s_adc_dev, 0, sizeof(s_adc_dev));
    s_adc_conv_pending = RT_FALSE;

    if (rt_mutex_init(&s_adc_dev.lock, DRV_ADC_DEV_NAME, RT_IPC_FLAG_PRIO) != RT_EOK)
    {
        LOG_E("mutex init failed");
        return -RT_ERROR;
    }

    /* 扫描节拍软定时器：只初始化，不启动；adc_open() 启动，adc_close() 停止。
     * 周期 5ms = DRV_ADC_SCAN_PERIOD_MS，RT_TICK_PER_SECOND=1000 时即 5 tick。 */
    rt_timer_init(&s_adc_scan_timer,
                  "adc_scan",
                  adc_scan_timer_timeout,
                  RT_NULL,
                  rt_tick_from_millisecond(DRV_ADC_SCAN_PERIOD_MS),
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);

    s_adc_dev.parent.type      = RT_Device_Class_ADC;
    s_adc_dev.parent.ops       = &adc_dev_ops;
    s_adc_dev.parent.user_data = &s_adc_dev;

    rr = rt_device_register(&s_adc_dev.parent, DRV_ADC_DEV_NAME, RT_DEVICE_FLAG_RDONLY);
    if (rr != RT_EOK)
    {
        LOG_E("register %s failed: %d", DRV_ADC_DEV_NAME, rr);
        (void)rt_timer_detach(&s_adc_scan_timer);
        rt_mutex_detach(&s_adc_dev.lock);
        return -RT_ERROR;
    }

    /* 静态创建温度算法线程；线程只做窗口换算，不阻塞等事件 */
    rr = rt_thread_init(&s_adc_thread,
                        "adc_srv",
                        adc_service_thread_entry,
                        RT_NULL,
                        s_adc_thread_stack,
                        sizeof(s_adc_thread_stack),
                        DRV_ADC_THREAD_PRIO,
                        DRV_ADC_THREAD_TICK);
    if (rr != RT_EOK)
    {
        LOG_E("adc service thread init failed: %d", rr);
        rt_device_unregister(&s_adc_dev.parent);
        (void)rt_timer_detach(&s_adc_scan_timer);
        rt_mutex_detach(&s_adc_dev.lock);
        return rr;
    }

    rr = rt_thread_startup(&s_adc_thread);
    if (rr != RT_EOK)
    {
        LOG_E("adc service thread startup failed: %d", rr);
        rt_device_unregister(&s_adc_dev.parent);
        (void)rt_timer_detach(&s_adc_scan_timer);
        rt_mutex_detach(&s_adc_dev.lock);
        return rr;
    }

    s_adc_driver_inited = RT_TRUE;
    LOG_I("%s registered", DRV_ADC_DEV_NAME);
    return RT_EOK;
}