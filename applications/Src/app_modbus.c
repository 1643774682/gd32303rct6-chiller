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
#define APP_PARAM_REG_COUNT         ((uint16_t)(REG_PARAM_END - REG_PARAM_START + 1U)) /* 200~235 共36个地址 */

static struct rt_mailbox s_cmd_mbox;
static rt_ubase_t        s_cmd_pool[APP_MODBUS_MBOX_SLOTS];
static rt_bool_t         s_mbox_ready = RT_FALSE;

static uint16_t s_param_shadow[APP_PARAM_REG_COUNT]; /* 上一次已同步的参数寄存器值 */
static uint16_t s_last_s0;                    /* 上一次 S0 值,边沿检测 */
static uint16_t s_last_s1;                    /* 上一次 S1 值,边沿检测 */
static uint16_t s_last_s2;                    /* 上一次 S2 值,边沿检测 */
static uint16_t s_last_s3;                    /* 上一次 S3 值,边沿检测 */
static rt_tick_t s_last_poll_tick;            /* 上一次命令轮询的 1ms 节拍 */
static uint8_t  s_cnt_100ms;                  /* 状态区刷新分频计数 */
static bool     s_reset_pending;              /* S4 已收到,等应答发完再复位 */

/* 把 app_params RAM 快照整体推到 Modbus 参数区（200~235，209 空地址填 0） */
static void app_modbus_push_params(void)
{
    uint16_t values[APP_PARAM_REG_COUNT];
    uint16_t i;
    uint16_t addr;
    param_id_t id;

    for (i = 0; i < APP_PARAM_REG_COUNT; i++)
    {
        addr = (uint16_t)(REG_PARAM_START + i);
        id   = drv_param_id_by_addr(addr);

        if (id == PARAM_ID_NONE)
        {
            values[i] = 0U;                 /* 209 为空地址 */
        }
        else
        {
            values[i] = (uint16_t)app_param_get_int16(id);
        }
        s_param_shadow[i] = values[i];
    }

    (void)mb_slave_set_block(REG_PARAM_START, values, APP_PARAM_REG_COUNT);
}

/* S0 启停：边沿触发，避免邮箱路径和 poll 兜底重复调用 */
static void app_modbus_apply_s0(uint16_t value)
{
    if (value == s_last_s0)
    {
        return;
    }

    s_last_s0 = value;
    app_control_on_power(value != 0U);
}

/* S1 设定温度：写入后按协议范围 + P09/P08 夹限，并回写实际生效值 */
static void app_modbus_apply_s1(uint16_t value)
{
    uint16_t clamped;

    if (value == s_last_s1)
    {
        return;
    }

    app_control_on_setpoint((int16_t)value);
    clamped = (uint16_t)app_control_get_setpoint();

    if (clamped != value)
    {
        (void)mb_slave_set_block(REG_CMD_S1_SET_TEMP, &clamped, 1U);
    }
    s_last_s1 = clamped;
}

/* S2 输出控制：bit0=臭氧，其余保留；故障时不允许开臭氧 */
static void app_modbus_apply_s2(uint16_t value)
{
    bool ozone_on;

    if (value == s_last_s2)
    {
        return;
    }
    s_last_s2 = value;

    ozone_on = ((value & 0x0001U) != 0U);
    if ((ozone_on == false) || (app_protect_is_fault() == false))
    {
        app_io_ozone_set(ozone_on);
    }
}

/* S3 水泵转速：0=停泵，1~100 启动；>100 按协议夹到 100 并回写寄存器 */
static void app_modbus_apply_s3(uint16_t value)
{
    uint16_t clamped;

    if (value == s_last_s3)
    {
        return;
    }

    clamped = (value > 100U) ? 100U : value;
    if (clamped != value)
    {
        (void)mb_slave_set_block(REG_CMD_S3_PUMP_SPEED, &clamped, 1U);
    }
    s_last_s3 = clamped;

    if (app_protect_is_fault() == false)
    {
        if (clamped == 0U)
        {
            app_io_pump_stop();
        }
        else
        {
            app_io_pump_start((uint8_t)clamped);
        }
    }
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
        app_modbus_apply_s0(value);
        break;

    case REG_CMD_S1_SET_TEMP:
        app_modbus_apply_s1(value);
        break;

    case REG_CMD_S2_OUTPUTS:
        app_modbus_apply_s2(value);
        break;

    case REG_CMD_S3_PUMP_SPEED:
        app_modbus_apply_s3(value);
        break;

    case REG_CMD_S4_REBOOT:
        if (value == 1U)
        {
            app_control_force_off();
            s_reset_pending = true;
        }
        (void)mb_slave_clear_cmd(REG_CMD_S4_REBOOT);
        break;

    case REG_CMD_S5_FACTORY:
        if (value == 1U)
        {
            app_params_restore_default();
            app_sensor_reapply_params();    /* P11 温度补偿恢复默认后重新下发 */
            app_modbus_push_params();       /* 默认值立刻回写寄存器，主机能读到 */
        }
        (void)mb_slave_clear_cmd(REG_CMD_S5_FACTORY);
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
    uint16_t cmds[REG_CMD_END - REG_CMD_START + 1U];
    uint16_t tset;

    /* 参数区上电镜像,供主机读取 */
    app_modbus_push_params();

    /* S0~S5 上电初值：S1 为当前设定温度，S3 为默认泵速，其余为 0 */
    tset = (uint16_t)app_control_get_setpoint();
    rt_memset(cmds, 0, sizeof(cmds));
    cmds[REG_CMD_S0_POWER      - REG_CMD_START] = 0U;
    cmds[REG_CMD_S1_SET_TEMP   - REG_CMD_START] = tset;
    cmds[REG_CMD_S2_OUTPUTS    - REG_CMD_START] = 0U;
    cmds[REG_CMD_S3_PUMP_SPEED - REG_CMD_START] = APP_PUMP_DUTY_DEFAULT;
    cmds[REG_CMD_S4_REBOOT     - REG_CMD_START] = 0U;
    cmds[REG_CMD_S5_FACTORY    - REG_CMD_START] = 0U;
    (void)mb_slave_set_block(REG_CMD_START, cmds,
                             (uint16_t)(REG_CMD_END - REG_CMD_START + 1U));

    s_last_s0        = 0U;
    s_last_s1        = tset;
    s_last_s2        = 0U;
    s_last_s3        = APP_PUMP_DUTY_DEFAULT;
    s_last_poll_tick = rt_tick_get();
    s_cnt_100ms      = 0;
    s_reset_pending  = false;
}

void app_modbus_poll(void)
{
    uint16_t v;
    uint16_t i;
    uint16_t addr;
    param_id_t id;
    rt_tick_t now;

    /* 先把邮箱里已到的命令处理掉，避免和下面寄存器兜底扫描重复处理 */
    app_modbus_handle_cmds();

    /* S4 复位挂起：等 Modbus 线程把应答发完（tx_busy=0）再复位 */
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

    /* S0~S3 水平命令：钩子已处理过则值相同不重复；邮箱满时这里兜底 */
    if (mb_slave_get_cmd(REG_CMD_S0_POWER, &v) == 0)
    {
        app_modbus_apply_s0(v);
    }

    /* 故障/重启全停回 STANDBY */
    if (app_control_phase() == APP_PH_STANDBY)
    {
        s_last_s0 = 0U;
    }

    if (mb_slave_get_cmd(REG_CMD_S1_SET_TEMP, &v) == 0)
    {
        app_modbus_apply_s1(v);
    }
    if (mb_slave_get_cmd(REG_CMD_S2_OUTPUTS, &v) == 0)
    {
        app_modbus_apply_s2(v);
    }
    if (mb_slave_get_cmd(REG_CMD_S3_PUMP_SPEED, &v) == 0)
    {
        app_modbus_apply_s3(v);
    }

    /* S4/S5 动作命令兜底：正常路径钩子已清寄存器，这里取到非 0 说明邮箱丢消息 */
    if (mb_slave_take_cmd(REG_CMD_S4_REBOOT, &v) == 0)
    {
        app_modbus_process_msg(((rt_ubase_t)REG_CMD_S4_REBOOT << 16) | v);
    }
    if (mb_slave_take_cmd(REG_CMD_S5_FACTORY, &v) == 0)
    {
        app_modbus_process_msg(((rt_ubase_t)REG_CMD_S5_FACTORY << 16) | v);
    }

    /* 主机写入参数区同步到 RAM（200~235，跳过 209 空地址） */
    for (i = 0; i < APP_PARAM_REG_COUNT; i++)
    {
        addr = (uint16_t)(REG_PARAM_START + i);
        id   = drv_param_id_by_addr(addr);
        if (id == PARAM_ID_NONE)
        {
            continue;
        }

        if (mb_slave_get_reg(addr, &v) != 0)
        {
            continue;
        }

        if (v != s_param_shadow[i])
        {
            s_param_shadow[i] = v;
            app_param_set_int16(id, (int16_t)v);

            /* P11 水温补偿修改后立即重新下发 ADC */
            if (id == PARAM_ID_P11)
            {
                app_sensor_reapply_params();
            }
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
    uint16_t status[REG_STATUS_END - REG_STATUS_START + 1U];
    uint16_t out_bits;
    uint16_t run_bits;

    /* C00:实际运行模式(0待机/1制冷/2制热/3制冷待机/4制热待机) */
    status[0] = (uint16_t)app_control_status_c04();

    /* C01:实际设定温度 0.1℃ */
    status[1] = (uint16_t)app_control_get_setpoint();

    /* C02~C04:进水/出水/环境温度，单位 0.1℃ */
    status[2] = (uint16_t)app_sensor_get(APP_SENSOR_INLET);
    status[3] = (uint16_t)app_sensor_get(APP_SENSOR_OUTLET);
    status[4] = (uint16_t)app_sensor_get(APP_SENSOR_ENV);

    /* C05:水流量 0.1L/min（虚假上报开关统一在 app_sensor_flow_0p1lpm 内处理） */
    status[5] = app_sensor_flow_0p1lpm();

    /* C06:水泵当前转速 0~100%（读 PWM 驱动实际 running/duty_percent） */
    status[6] = (uint16_t)app_io_pump_get_duty();

    /* C07 Output status1：bit0 压缩机,bit1 AC风机,bit2 四通阀,bit3 水泵,bit4 臭氧 */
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
    status[7] = out_bits;

    /* C08 Operating status2：bit0 化霜；bit1 防冻固定上报 0 */
    run_bits = 0;
    if (app_control_phase() == APP_PH_DEFROST)
    {
        run_bits |= 0x0001U;
    }
    status[8] = run_bits;

    /* C09 七路传感器故障位（bit0~bit6），C10 系统故障位 */
    status[9]  = app_protect_sensor_bits();
    status[10] = app_protect_system_bits();

    /* C11 软件版本，uint16 固定上报 1 */
    status[11] = APP_SOFTWARE_VERSION;

    (void)mb_slave_set_status_block((rt_uint16_t)REG_STATUS_START, status,
                                    (uint16_t)(REG_STATUS_END - REG_STATUS_START + 1U));
}