#include "app_modbus.h"
#include "app_config.h"
#include "app_control.h"
#include "app_params.h"
#include "app_sensor.h"
#include "app_protect.h"
#include "app_io.h"
#include "app_task.h"

#include "mb_slave.h"
#include "gd32f30x.h"

#define APP_MODBUS_MBOX_SLOTS       8

static struct rt_mailbox s_cmd_mbox;
static rt_ubase_t        s_cmd_pool[APP_MODBUS_MBOX_SLOTS];
static rt_bool_t         s_mbox_ready = RT_FALSE;

static uint16_t s_param_shadow[PARAM_NUM];    /* 上一次已同步的参数值 */
static uint16_t s_last_s0;                    /* 上一次 S0 值,边沿检测 */
static uint16_t s_last_s1;                    /* 上一次 S1 值,边沿检测 */
static rt_tick_t s_last_poll_tick;            /* 上一次命令轮询的 1ms 节拍 */
static uint8_t  s_cnt_100ms;                  /* 状态区刷新分频计数 */
static bool     s_reset_pending;              /* S3 已收到,等应答发完再复位 */

/* 把 app_params RAM 快照整体推到 Modbus 参数区 */
static void app_modbus_push_params(void)
{
    uint16_t values[PARAM_NUM];
    uint16_t i;

    for (i = 0; i < (uint16_t)PARAM_NUM; i++)
    {
        values[i]         = (uint16_t)app_param_get_int16((param_id_t)(i + 1U));
        s_param_shadow[i] = values[i];
    }

    (void)mb_slave_set_block(REG_PARAM_START, values, (uint16_t)PARAM_NUM);
}

/* mb_slave 写命令区钩子：只做非阻塞投递，不在这里做业务动作。
 * 上下文是 Modbus 线程（持有协议栈上下文，但已释放 mb_slave 寄存器锁）。 */
static void app_modbus_write_hook(rt_uint16_t addr, rt_uint16_t value)
{
    rt_ubase_t msg;

    if (!s_mbox_ready)
    {
        return;
    }
    if ((addr < REG_CMD_START) || (addr > REG_CMD_END))
    {
        return;
    }

    msg = ((rt_ubase_t)addr << 16) | (rt_ubase_t)value;
    (void)rt_mb_send(&s_cmd_mbox, msg);
    app_task_post_event(APP_EVT_MODBUS_CMD);
}

/* 处理一条命令消息（由工作线程执行） */
static void app_modbus_process_msg(rt_ubase_t msg)
{
    rt_uint16_t addr = (rt_uint16_t)((msg >> 16) & 0xFFFFU);
    rt_uint16_t value = (rt_uint16_t)(msg & 0xFFFFU);

    switch (addr)
    {
    case REG_CMD_S0_POWER:
        s_last_s0 = value;
        app_control_on_power(value != 0U);
        break;

    case REG_CMD_S1_SET_TEMP:
        if (value != s_last_s1)
        {
            uint16_t clamped;

            app_control_on_setpoint((int16_t)value);
            clamped = (uint16_t)app_control_get_setpoint();

            if (clamped != value)
            {
                (void)mb_slave_set_block(REG_CMD_S1_SET_TEMP, &clamped, 1U);
            }
            s_last_s1 = clamped;
        }
        break;

    case REG_CMD_S2_FACTORY:
        if (value == 1U)
        {
            app_params_restore_default();
            app_modbus_push_params();       /* 默认值立刻回写寄存器，主机能读到 */
        }
        (void)mb_slave_clear_cmd(REG_CMD_S2_FACTORY);
        break;

    case REG_CMD_S3_REBOOT:
        if (value == 1U)
        {
            app_control_force_off();
            s_reset_pending = true;
        }
        (void)mb_slave_clear_cmd(REG_CMD_S3_REBOOT);
        break;

    case REG_CMD_S4_OZONE:
        if (app_protect_is_fault() == false)
        {
            app_io_ozone_set(value != 0U);
        }
        (void)mb_slave_clear_cmd(REG_CMD_S4_OZONE);
        break;

    default:
        break;
    }
}

void app_modbus_ipc_init(void)
{
    if (s_mbox_ready)
    {
        return;
    }

    if (rt_mb_init(&s_cmd_mbox, "app_mb", s_cmd_pool, APP_MODBUS_MBOX_SLOTS,
                   RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        rt_kprintf("[app] modbus mailbox init failed\n");
        return;
    }

    s_mbox_ready = RT_TRUE;

    /* 必须在 mb_slave_init() 之前注册；mb_slave_init 不会清掉这个钩子 */
    mb_slave_set_write_hook(app_modbus_write_hook);
}

/* 工作线程收到 APP_EVT_MODBUS_CMD 后调用：非阻塞排空邮箱 */
void app_modbus_handle_cmds(void)
{
    rt_ubase_t msg;
    rt_int32_t ret;

    if (!s_mbox_ready)
    {
        return;
    }

    while (1)
    {
        ret = rt_mb_recv(&s_cmd_mbox, &msg, 0);
        if (ret != RT_EOK)
        {
            break;
        }
        app_modbus_process_msg(msg);
    }
}

void app_modbus_init(void)
{
    uint16_t tset;

    /* 参数区上电镜像,供主机读取 */
    app_modbus_push_params();

    /* S1 设定温度 */
    tset = (uint16_t)app_control_get_setpoint();
    (void)mb_slave_set_block(REG_CMD_S1_SET_TEMP, &tset, 1U);

    s_last_s0      = 0;
    s_last_s1      = tset;
    s_last_poll_tick = rt_tick_get();
    s_cnt_100ms    = 0;
    s_reset_pending = false;
}

void app_modbus_poll(void)
{
    uint16_t v;
    uint16_t i;
    rt_tick_t now;

    /* 先把邮箱里已到的命令处理掉，避免和下面寄存器兜底扫描重复处理 */
    app_modbus_handle_cmds();

    /* S3 复位挂起：等 Modbus 线程把应答发完（tx_busy=0）再复位 */
    if (s_reset_pending)
    {
        if (mb_slave_is_tx_busy() == RT_FALSE)
        {
            NVIC_SystemReset();
        }
        return;
    }

    /* 10ms 分频（RT_TICK_PER_SECOND=1000，1 tick=1ms） */
    now = rt_tick_get();
    if ((now - s_last_poll_tick) < 10U)
    {
        return;
    }
    s_last_poll_tick = now;

    /* S0 启动/停止：钩子已处理过则值相同不重复；邮箱满时这里兜底 */
    if (mb_slave_get_cmd(REG_CMD_S0_POWER, &v) == 0)
    {
        if (v != s_last_s0)
        {
            s_last_s0 = v;
            app_control_on_power(v != 0U);
        }
    }

    /* 故障/重启全停回 STANDBY */
    if (app_control_phase() == APP_PH_STANDBY)
    {
        s_last_s0 = 0;
    }

    /* S1 设定温度 */
    if (mb_slave_get_cmd(REG_CMD_S1_SET_TEMP, &v) == 0)
    {
        if (v != s_last_s1)
        {
            uint16_t clamped;

            app_control_on_setpoint((int16_t)v);
            clamped = (uint16_t)app_control_get_setpoint();

            if (clamped != v)
            {
                (void)mb_slave_set_block(REG_CMD_S1_SET_TEMP, &clamped, 1U);
            }
            s_last_s1 = clamped;
        }
    }

    /* S2/S3/S4 兜底：正常路径钩子已清寄存器，这里取到非 0 说明邮箱丢消息 */
    if (mb_slave_take_cmd(REG_CMD_S2_FACTORY, &v) == 0)
    {
        app_modbus_process_msg(((rt_ubase_t)REG_CMD_S2_FACTORY << 16) | v);
    }
    if (mb_slave_take_cmd(REG_CMD_S3_REBOOT, &v) == 0)
    {
        app_modbus_process_msg(((rt_ubase_t)REG_CMD_S3_REBOOT << 16) | v);
    }
    if (mb_slave_take_cmd(REG_CMD_S4_OZONE, &v) == 0)
    {
        app_modbus_process_msg(((rt_ubase_t)REG_CMD_S4_OZONE << 16) | v);
    }

    /* 主机写入参数区同步到 RAM */
    for (i = 0; i < (uint16_t)PARAM_NUM; i++)
    {
        if (mb_slave_get_reg((uint16_t)(REG_PARAM_START + i), &v) != 0)
        {
            continue;
        }

        if (v != s_param_shadow[i])
        {
            s_param_shadow[i] = v;
            app_param_set_int16((param_id_t)(i + 1U), (int16_t)v);
        }
    }

    /* 状态区刷新:100ms 一次 */
    s_cnt_100ms++;
    if (s_cnt_100ms >= 10U)
    {
        s_cnt_100ms = 0;
        app_modbus_refresh_status();
    }
}

void app_modbus_refresh_status(void)
{
    uint16_t status[16];
    uint16_t out_bits;
    uint16_t run_bits;
    uint16_t i;

    /* C00~C02:三路温度,单位 0.1℃ */
    status[0] = (uint16_t)app_sensor_get(APP_SENSOR_INLET);
    status[1] = (uint16_t)app_sensor_get(APP_SENSOR_EXHAUST);
    status[2] = (uint16_t)app_sensor_get(APP_SENSOR_ENV);

    /* C03:水流量 0.1L/min（虚假上报开关统一在 app_sensor_flow_0p1lpm 内处理） */
    status[3] = app_sensor_flow_0p1lpm();

    /* C04:实际运行模式(0待机/1制冷/2制热/3制冷待机/4制热待机) */
    status[4] = (uint16_t)app_control_status_c04();

    /* C05:输出状态位（读驱动/继电器实际回读，读的不是业务目标值） */
    out_bits = 0;
    if (app_io_comp_is_on())
    {
        out_bits |= 0x0001U;
    }
    if (app_io_fan_is_on())
    {
        out_bits |= 0x0002U;
    }
    if (app_io_valve_readback() == APP_MODE_COOL)
    {
        out_bits |= 0x0004U;
    }
    if (app_io_pump_is_on())
    {
        out_bits |= 0x0008U;
    }
    if (app_io_ozone_is_on())
    {
        out_bits |= 0x0010U;
    }
    if (app_io_eev_is_moving())
    {
        out_bits |= 0x0020U;
    }
    status[5] = out_bits;

    /* C06:运行状态位,bit0=正在化霜 */
    run_bits = 0;
    if (app_control_phase() == APP_PH_DEFROST)
    {
        run_bits |= 0x0001U;
    }
    status[6] = run_bits;

    /* C07:EEV 数值(当前实际走步 *10) */
    status[7] = (uint16_t)((uint32_t)app_io_eev_position() * 10U);

    /* C08~C13:预留,保持 0 */
    for (i = 8U; i <= 13U; i++)
    {
        status[i] = 0U;
    }

    /* C14:传感器故障位,C15:系统故障位 */
    status[14] = app_protect_sensor_bits();
    status[15] = app_protect_system_bits();

    (void)mb_slave_set_status_block((rt_uint16_t)REG_STATUS_START, status, 16U);
}