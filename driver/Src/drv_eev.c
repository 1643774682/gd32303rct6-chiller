#include "drv_eev.h"

#include <rtdevice.h>
#include <board.h>

#ifndef RT_USING_DEVICE_OPS
#error "drv_eev requires RT_USING_DEVICE_OPS enabled in rtconfig.h"
#endif

#define DBG_TAG    "drv_eev"
#define DBG_LVL    DBG_INFO
#include <rtdbg.h>

/* ==================== 引脚与相位表 ==================== */

/* 四个引脚在运行时用 GET_PIN() 生成，放静态 const 表会受常量表达式限制 */
static rt_base_t eev_pin_get(rt_uint8_t idx)
{
    switch (idx)
    {
    case 0U: return GET_PIN(C, 9);      /* A 相：PC9 */
    case 1U: return GET_PIN(A, 8);      /* B 相：PA8 */
    case 2U: return GET_PIN(A, 11);     /* C 相：PA11 */
    case 3U: return GET_PIN(A, 12);     /* D 相：PA12 */
    default: return -1;
    }
}

/* 8 拍相位表：bit0=A, bit1=B, bit2=C, bit3=D */
static const rt_uint8_t s_phase_tab[8] =
{
    0x01U,      /* A */
    0x03U,      /* A+B */
    0x02U,      /* B */
    0x06U,      /* B+C */
    0x04U,      /* C */
    0x0CU,      /* C+D */
    0x08U,      /* D */
    0x09U       /* D+A */
};

/* 内部状态机上下文 */
typedef struct
{
    rt_uint8_t  state;                  /* drv_eev_state_t */
    rt_uint8_t  phase_idx;              /* 当前 8 拍索引 */
    rt_int8_t   dir;                    /* 方向 +/-1 */
    rt_uint8_t  homed;                  /* 1=位置可信 */
    rt_uint16_t position;               /* 当前绝对步数 */
    rt_uint16_t target;                 /* 目标绝对步数 */
    rt_int16_t  remaining;              /* 剩余步数，带符号 */
    rt_uint16_t tick_cnt;               /* 1ms 计数，到间隔才走一拍 */
    rt_uint16_t hold_cnt;               /* 到位保持励磁计数 */
    rt_uint16_t ramp_cnt;               /* 本轮动作已走步数，用于加减速 */
    rt_uint32_t total_steps;            /* 累计步数 */
} eev_ctx_t;

/* 单设备实例 */
typedef struct
{
    struct rt_device    parent;         /* rt_device 框架对象（第一个成员） */
    struct rt_mutex     lock;           /* 保护 open/close/read/control */
    volatile rt_bool_t  hw_inited;      /* 4 个引脚是否已配置 */
    volatile rt_bool_t  running;        /* 1=1ms 软定时器正在运行 */
} drv_eev_dev_t;

static drv_eev_dev_t s_eev_dev;
static eev_ctx_t     s_ctx;
static struct rt_timer s_tick_timer;
static rt_bool_t     s_eev_driver_inited = RT_FALSE;

/* ==================== 底层相位输出 ==================== */

/* 四相全部断电（必须在临界区或单线程安全时机调用） */
static void eev_all_off(void)
{
    rt_uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        rt_pin_write(eev_pin_get(i), PIN_LOW);
    }
}

/* 按相位掩码输出四相 */
static void eev_write_phase(rt_uint8_t mask)
{
    rt_uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        rt_pin_write(eev_pin_get(i),
                     ((mask & (rt_uint8_t)(1U << i)) != 0U) ? PIN_HIGH : PIN_LOW);
    }
}

/* 算当前这一拍应该间隔多少 ms（起步/收尾各 16 步线性斜坡） */
static rt_uint16_t eev_get_interval(void)
{
    rt_uint16_t done;
    rt_int16_t  rem;

    if (s_ctx.ramp_cnt < DRV_EEV_RAMP_STEPS)
    {
        done = s_ctx.ramp_cnt;
        return (rt_uint16_t)(DRV_EEV_RAMP_START_MS -
               (((DRV_EEV_RAMP_START_MS - DRV_EEV_STEP_INTERVAL_MS) * done)
                / DRV_EEV_RAMP_STEPS));
    }

    rem = s_ctx.remaining;
    if (rem < 0)
    {
        rem = (rt_int16_t)(-rem);
    }

    if (rem < (rt_int16_t)DRV_EEV_RAMP_STEPS)
    {
        done = (rt_uint16_t)(DRV_EEV_RAMP_STEPS - (rt_uint16_t)rem);
        return (rt_uint16_t)(DRV_EEV_STEP_INTERVAL_MS +
               (((DRV_EEV_RAMP_START_MS - DRV_EEV_STEP_INTERVAL_MS) * done)
                / DRV_EEV_RAMP_STEPS));
    }

    return DRV_EEV_STEP_INTERVAL_MS;
}

/* 推进一拍相位；调用者需已关中断 */
static void eev_step_once(void)
{
    rt_uint8_t mask;

    if (s_ctx.dir > 0)
    {
        s_ctx.phase_idx = (rt_uint8_t)((s_ctx.phase_idx + 1U) & 0x07U);
    }
    else
    {
        s_ctx.phase_idx = (rt_uint8_t)((s_ctx.phase_idx + 7U) & 0x07U);
    }

    mask = s_phase_tab[s_ctx.phase_idx];
    eev_write_phase(mask);

    s_ctx.total_steps++;
    s_ctx.ramp_cnt++;

    /* 归零过程：不更新 position，走完 516 步后把当前位置认作 0 并保持励磁 */
    if (s_ctx.state == (rt_uint8_t)DRV_EEV_STATE_HOMING)
    {
        if (s_ctx.remaining > 0)
        {
            s_ctx.remaining--;
        }

        if (s_ctx.remaining <= 0)
        {
            s_ctx.position = 0U;
            s_ctx.target   = 0U;
            s_ctx.homed    = 1U;
            s_ctx.state    = (rt_uint8_t)DRV_EEV_STATE_HOLD;
            s_ctx.hold_cnt = 0U;
            s_ctx.ramp_cnt = 0U;
            s_ctx.tick_cnt = 0U;
        }
        return;
    }

    /* 定位过程：按剩余步数更新 position */
    if (s_ctx.remaining > 0)
    {
        s_ctx.remaining--;
        if (s_ctx.position < DRV_EEV_TOTAL_STEPS)
        {
            s_ctx.position++;
        }
    }
    else if (s_ctx.remaining < 0)
    {
        s_ctx.remaining++;
        if (s_ctx.position > 0U)
        {
            s_ctx.position--;
        }
    }

    if (s_ctx.remaining == 0)
    {
        s_ctx.state    = (rt_uint8_t)DRV_EEV_STATE_HOLD;
        s_ctx.hold_cnt = 0U;
        s_ctx.ramp_cnt = 0U;
        s_ctx.tick_cnt = 0U;
    }
}

/* 1ms 节拍处理（调用者需已关中断） */
static void eev_tick_process(void)
{
    /* 到位保持：计满 500ms 后四相全断，进入 READY */
    if (s_ctx.state == (rt_uint8_t)DRV_EEV_STATE_HOLD)
    {
        s_ctx.hold_cnt++;
        if (s_ctx.hold_cnt >= DRV_EEV_HOLD_EXCITE_MS)
        {
            eev_all_off();
            s_ctx.hold_cnt = 0U;
            s_ctx.state    = (rt_uint8_t)DRV_EEV_STATE_READY;
        }
        return;
    }

    /* 只有归零/定位状态才走步 */
    if ((s_ctx.state != (rt_uint8_t)DRV_EEV_STATE_HOMING) &&
        (s_ctx.state != (rt_uint8_t)DRV_EEV_STATE_MOVING))
    {
        return;
    }

    s_ctx.tick_cnt++;
    if (s_ctx.tick_cnt < eev_get_interval())
    {
        return;
    }

    s_ctx.tick_cnt = 0U;
    eev_step_once();
}

/* 1ms 软定时器回调（timer 线程上下文） */
static void eev_tick_timeout(void *parameter)
{
    rt_base_t level;

    (void)parameter;

    if (!s_eev_dev.running || !s_eev_dev.hw_inited)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    if (s_eev_dev.running)
    {
        eev_tick_process();
    }
    rt_hw_interrupt_enable(level);
}

/* ==================== 内部操作（调用者已持有 s_eev_dev.lock） ==================== */

/* 归零：向关阀方向走 516 步 */
static rt_err_t eev_do_home(void)
{
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    if (s_ctx.state == (rt_uint8_t)DRV_EEV_STATE_HOMING)
    {
        rt_hw_interrupt_enable(level);
        return RT_EOK;                  /* 已经在归零，直接返回成功 */
    }

    s_ctx.dir       = DRV_EEV_DIR_CLOSE;
    s_ctx.remaining = (rt_int16_t)DRV_EEV_HOME_STEPS;
    s_ctx.state     = (rt_uint8_t)DRV_EEV_STATE_HOMING;
    s_ctx.homed     = 0U;
    s_ctx.phase_idx = 0U;               /* 从 A 相起步 */
    s_ctx.tick_cnt  = 0U;
    s_ctx.hold_cnt  = 0U;
    s_ctx.ramp_cnt  = 0U;
    s_ctx.target    = 0U;
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

/* 设置绝对位置（0~500），未归零不允许定位；调用者需已关中断 */
static rt_err_t eev_set_position_locked(rt_uint16_t pos)
{
    rt_int16_t diff;
    rt_err_t result = RT_EOK;

    if (s_ctx.homed == 0U)
    {
        result = -RT_EPERM;             /* 未归零，位置不可信 */
    }
    else if (s_ctx.state == (rt_uint8_t)DRV_EEV_STATE_HOMING)
    {
        result = -RT_EBUSY;             /* 正在归零，暂不接受定位 */
    }
    else
    {
        diff = (rt_int16_t)((rt_int16_t)pos - (rt_int16_t)s_ctx.position);

        if (diff == 0)
        {
            s_ctx.state     = (rt_uint8_t)DRV_EEV_STATE_READY;
            s_ctx.target    = pos;
            s_ctx.remaining = 0;
            s_ctx.tick_cnt  = 0U;
            s_ctx.ramp_cnt  = 0U;
            s_ctx.hold_cnt  = 0U;
            eev_all_off();
        }
        else
        {
            s_ctx.target    = pos;
            s_ctx.remaining = diff;
            s_ctx.dir       = (diff > 0) ? DRV_EEV_DIR_OPEN : DRV_EEV_DIR_CLOSE;
            s_ctx.state     = (rt_uint8_t)DRV_EEV_STATE_MOVING;
            s_ctx.tick_cnt  = 0U;
            s_ctx.ramp_cnt  = 0U;
            s_ctx.hold_cnt  = 0U;
        }
    }

    return result;
}

/* 设置绝对位置（0~500），未归零不允许定位 */
static rt_err_t eev_do_set_position(rt_uint16_t pos)
{
    rt_base_t level;
    rt_err_t result;

    if (pos > DRV_EEV_TOTAL_STEPS)
    {
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();
    result = eev_set_position_locked(pos);
    rt_hw_interrupt_enable(level);

    return result;
}

/* 按开度百分比定位（0% 走真正的全关 0 步，其余带 32 步开阀脉冲补偿） */
static rt_err_t eev_do_set_opening(rt_uint8_t percent)
{
    rt_uint16_t step;

    if (percent > 100U)
    {
        return -RT_EINVAL;
    }

    if (percent == 0U)
    {
        return eev_do_set_position(0U);
    }

    step = (rt_uint16_t)(DRV_EEV_OPEN_PULSE +
           (rt_uint16_t)(((rt_uint32_t)(DRV_EEV_TOTAL_STEPS - DRV_EEV_OPEN_PULSE) * percent) / 100U));

    return eev_do_set_position(step);
}

/* 相对移动，结果限幅到 0~500。
 * 读取当前位置、算目标、改状态机放在同一个临界区里完成，
 * 避免计算期间 1ms tick 正好走了一步导致目标差一拍。 */
static rt_err_t eev_do_move_steps(rt_int16_t steps)
{
    rt_int32_t new_pos;
    rt_base_t level;
    rt_err_t result;

    level = rt_hw_interrupt_disable();
    if (s_ctx.homed == 0U)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EPERM;
    }

    new_pos = (rt_int32_t)s_ctx.position + (rt_int32_t)steps;
    if (new_pos < 0)
    {
        new_pos = 0;
    }
    if (new_pos > (rt_int32_t)DRV_EEV_TOTAL_STEPS)
    {
        new_pos = (rt_int32_t)DRV_EEV_TOTAL_STEPS;
    }

    result = eev_set_position_locked((rt_uint16_t)new_pos);
    rt_hw_interrupt_enable(level);

    return result;
}

/* 停止运动：进入保持励磁状态，500ms 后由 1ms 节拍自动断电；位置可信标志保留 */
static rt_err_t eev_do_stop(void)
{
    rt_base_t level;

    level = rt_hw_interrupt_disable();
    s_ctx.remaining = 0;
    s_ctx.tick_cnt  = 0U;
    s_ctx.hold_cnt  = 0U;
    s_ctx.state     = (rt_uint8_t)DRV_EEV_STATE_HOLD;
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

/* 拷贝运行信息 */
static rt_err_t eev_do_get_info(drv_eev_info_t *out)
{
    rt_base_t level;

    if (out == RT_NULL)
    {
        return -RT_EINVAL;
    }

    level = rt_hw_interrupt_disable();
    out->position    = s_ctx.position;
    out->target      = s_ctx.target;
    out->remaining   = s_ctx.remaining;
    out->interval_ms = DRV_EEV_STEP_INTERVAL_MS;
    out->total_steps = s_ctx.total_steps;
    out->state       = s_ctx.state;
    out->homed       = s_ctx.homed;
    out->dir         = s_ctx.dir;
    out->phase_idx   = s_ctx.phase_idx;
    rt_hw_interrupt_enable(level);

    return RT_EOK;
}

/* 硬件初始化：4 个引脚先写低再切推挽输出，避免上电瞬间误励磁 */
static void eev_hw_init(void)
{
    rt_uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        rt_pin_write(eev_pin_get(i), PIN_LOW);
    }
    for (i = 0U; i < 4U; i++)
    {
        rt_pin_mode(eev_pin_get(i), PIN_MODE_OUTPUT);
    }
    eev_all_off();

    rt_memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.state = (rt_uint8_t)DRV_EEV_STATE_IDLE;
    s_ctx.homed = 0U;
}

/* ==================== rt_device 接口 ==================== */

static rt_err_t eev_open(rt_device_t dev, rt_uint16_t oflag)
{
    drv_eev_dev_t *d = (drv_eev_dev_t *)dev;
    rt_err_t rr;
    rt_base_t level;

    (void)oflag;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    if (!d->hw_inited)
    {
        eev_hw_init();
        d->hw_inited = RT_TRUE;
    }

    level = rt_hw_interrupt_disable();
    d->running = RT_TRUE;
    rt_hw_interrupt_enable(level);

    rr = rt_timer_start(&s_tick_timer);
    if (rr != RT_EOK)
    {
        level = rt_hw_interrupt_disable();
        d->running = RT_FALSE;
        rt_hw_interrupt_enable(level);
        rt_mutex_release(&d->lock);
        return rr;
    }

    rt_mutex_release(&d->lock);
    return RT_EOK;
}

static rt_err_t eev_close(rt_device_t dev)
{
    drv_eev_dev_t *d = (drv_eev_dev_t *)dev;
    rt_base_t level;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    level = rt_hw_interrupt_disable();
    d->running = RT_FALSE;
    rt_hw_interrupt_enable(level);

    (void)rt_timer_stop(&s_tick_timer);

    /* 关闭即安全断电，并丢弃位置可信标志：中途关闭可能停在任意步，
     * 下次打开必须重新 HOME 才能定位。 */
    level = rt_hw_interrupt_disable();
    rt_memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.state = (rt_uint8_t)DRV_EEV_STATE_IDLE;
    s_ctx.homed = 0U;
    eev_all_off();
    rt_hw_interrupt_enable(level);

    rt_mutex_release(&d->lock);
    return RT_EOK;
}

static rt_ssize_t eev_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    drv_eev_dev_t *d = (drv_eev_dev_t *)dev;
    rt_err_t rr;

    (void)pos;

    if (buffer == RT_NULL || size < sizeof(drv_eev_info_t))
    {
        return 0;
    }

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);
    rr = eev_do_get_info((drv_eev_info_t *)buffer);
    rt_mutex_release(&d->lock);

    return (rr == RT_EOK) ? (rt_ssize_t)sizeof(drv_eev_info_t) : 0;
}

static rt_err_t eev_control(rt_device_t dev, int cmd, void *args)
{
    drv_eev_dev_t *d = (drv_eev_dev_t *)dev;
    rt_err_t result = RT_EOK;

    rt_mutex_take(&d->lock, RT_WAITING_FOREVER);

    if (!d->hw_inited || !d->running)
    {
        rt_mutex_release(&d->lock);
        return -RT_EIO;                 /* 先 rt_device_open() 再 control */
    }

    switch (cmd)
    {
    case DRV_EEV_CMD_HOME:
        result = eev_do_home();
        break;

    case DRV_EEV_CMD_SET_POSITION:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        result = eev_do_set_position(*(const rt_uint16_t *)args);
        break;

    case DRV_EEV_CMD_SET_OPENING:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        result = eev_do_set_opening(*(const rt_uint8_t *)args);
        break;

    case DRV_EEV_CMD_MOVE_STEPS:
        if (args == RT_NULL)
        {
            result = -RT_EINVAL;
            break;
        }
        result = eev_do_move_steps(*(const rt_int16_t *)args);
        break;

    case DRV_EEV_CMD_STOP:
        result = eev_do_stop();
        break;

    case DRV_EEV_CMD_GET_INFO:
        result = eev_do_get_info((drv_eev_info_t *)args);
        break;

    default:
        result = -RT_ENOSYS;
        break;
    }

    rt_mutex_release(&d->lock);
    return result;
}

static const struct rt_device_ops eev_dev_ops =
{
    .init    = RT_NULL,
    .open    = eev_open,
    .close   = eev_close,
    .read    = eev_read,
    .write   = RT_NULL,
    .control = eev_control,
};

/* ==================== 注册入口 ==================== */

int drv_eev_init(void)
{
    rt_err_t rr;

    if (s_eev_driver_inited)
    {
        return RT_EOK;
    }

    rt_memset(&s_eev_dev, 0, sizeof(s_eev_dev));

    if (rt_mutex_init(&s_eev_dev.lock, DRV_EEV_DEV_NAME, RT_IPC_FLAG_PRIO) != RT_EOK)
    {
        LOG_E("mutex init failed");
        return -RT_ERROR;
    }

    s_eev_dev.parent.type      = RT_Device_Class_Miscellaneous;
    s_eev_dev.parent.ops       = &eev_dev_ops;
    s_eev_dev.parent.user_data = &s_eev_dev;

    rr = rt_device_register(&s_eev_dev.parent, DRV_EEV_DEV_NAME, RT_DEVICE_FLAG_RDWR);
    if (rr != RT_EOK)
    {
        LOG_E("register %s failed: %d", DRV_EEV_DEV_NAME, rr);
        rt_mutex_detach(&s_eev_dev.lock);
        return -RT_ERROR;
    }

    /* 1ms 周期软定时器：open 启动、close 停止，回调在 timer 线程执行 */
    rt_timer_init(&s_tick_timer,
                  "eev_tick",
                  eev_tick_timeout,
                  RT_NULL,
                  rt_tick_from_millisecond(DRV_EEV_TICK_PERIOD_MS),
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);

    s_eev_driver_inited = RT_TRUE;
    LOG_I("%s registered", DRV_EEV_DEV_NAME);
    return RT_EOK;
}