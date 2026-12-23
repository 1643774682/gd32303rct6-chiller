#include "mb_slave.h"
#include "drv_param.h"

#include <rtdevice.h>

#include <agile_modbus.h>
#include <agile_modbus_rtu.h>
#include <agile_modbus_slave_util.h>

#define DBG_TAG    "mb"
#define DBG_LVL    DBG_LOG
#include <rtdbg.h>

#define MB_THREAD_STACK_SIZE   2048
#define MB_THREAD_PRIO         25
#define MB_THREAD_TICK         10

#define MB_RX_BUFSZ            256

#define MB_FUNC_READ_HOLDING   0x03
#define MB_FUNC_WRITE_MULTIPLE 0x10

/* ------------------------- 全局对象 ------------------------- */
static rt_device_t s_uart = RT_NULL;
static struct rt_semaphore g_rx_sem;

/* 256 个保持寄存器,支持读取目标区间，由互斥锁保护 */
static rt_uint16_t s_hold_regs[MB_REG_COUNT];
static struct rt_mutex s_reg_lock;
static rt_bool_t s_reg_lock_inited = RT_FALSE;
static rt_bool_t s_inited = RT_FALSE;

/* 写命令回调 */
static volatile mb_write_hook_t s_write_hook = RT_NULL;

/* Modbus 线程正在收帧/发响应标志，供 S3 复位前判断 */
static volatile rt_uint8_t s_tx_busy = 0U;

/* 诊断统计 */
static mb_diag_t s_diag;

static struct rt_thread s_mb_thread;
rt_align(RT_ALIGN_SIZE) static rt_uint8_t s_mb_stack[MB_THREAD_STACK_SIZE];

static rt_uint8_t g_read_buf[MB_RX_BUFSZ];
static rt_uint8_t g_send_buf[MB_RX_BUFSZ];

static agile_modbus_rtu_t g_ctx_rtu;
static agile_modbus_slave_util_t s_slave_util;

/* 地址区间判断 */
static rt_bool_t mb_is_status_addr(rt_uint16_t addr)
{
    return (addr >= REG_STATUS_START) && (addr <= REG_STATUS_END);
}

static rt_bool_t mb_is_cmd_addr(rt_uint16_t addr)
{
    return (addr >= REG_CMD_START) && (addr <= REG_CMD_END);
}

static rt_bool_t mb_is_param_area(rt_uint16_t addr)
{
    /* 200~255 都是 holding_reg 里参数区读范围；其中只有 200~235
     * （drv_param_addr_valid）才是可写/有定义的参数地址。 */
    return (addr >= REG_PARAM_START) && (addr <= REG_REG_AREA_END);
}

static rt_bool_t mb_is_writable_addr(rt_uint16_t addr)
{
    if (mb_is_cmd_addr(addr))
    {
        return RT_TRUE;
    }
    if (mb_is_param_area(addr))
    {
        return drv_param_addr_valid(addr);
    }
    return RT_FALSE;
}

/* --------------------- 诊断与命令通知辅助 --------------------- */
static void mb_diag_note_error(rt_int32_t err)
{
    s_diag.last_result = err;
}

void mb_slave_set_write_hook(mb_write_hook_t hook)
{
    s_write_hook = hook;
}

/* --------------------- slave_util 回调 --------------------- */
static int mb_status_get(void *buf, int bufsz)
{
    rt_uint16_t *dst = (rt_uint16_t *)buf;
    rt_uint32_t i;

    (void)bufsz;
    rt_mutex_take(&s_reg_lock, RT_WAITING_FOREVER);
    for (i = 0U; i < (REG_STATUS_END - REG_STATUS_START + 1U); i++)
    {
        dst[i] = s_hold_regs[REG_STATUS_START + i];
    }
    rt_mutex_release(&s_reg_lock);
    return 0;
}

static int mb_cmd_get(void *buf, int bufsz)
{
    rt_uint16_t *dst = (rt_uint16_t *)buf;
    rt_uint32_t i;

    (void)bufsz;
    rt_mutex_take(&s_reg_lock, RT_WAITING_FOREVER);
    for (i = 0U; i < (REG_CMD_END - REG_CMD_START + 1U); i++)
    {
        dst[i] = s_hold_regs[REG_CMD_START + i];
    }
    rt_mutex_release(&s_reg_lock);
    return 0;
}

static int mb_param_get(void *buf, int bufsz)
{
    rt_uint16_t *dst = (rt_uint16_t *)buf;
    rt_uint32_t i;

    (void)bufsz;
    rt_mutex_take(&s_reg_lock, RT_WAITING_FOREVER);
    for (i = 0U; i < (REG_PARAM_END - REG_PARAM_START + 1U); i++)
    {
        dst[i] = s_hold_regs[REG_PARAM_START + i];
    }
    rt_mutex_release(&s_reg_lock);
    return 0;
}

static int mb_cmd_set(int index, int len, void *buf, int bufsz)
{
    rt_uint16_t *ptr = (rt_uint16_t *)buf;
    rt_uint16_t vals[REG_CMD_END - REG_CMD_START + 1U];
    mb_write_hook_t hook;
    int i;

    (void)bufsz;
    if ((index < 0) || (len <= 0) ||
        ((index + len) > (int)(REG_CMD_END - REG_CMD_START + 1U)))
    {
        return -AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }

    rt_mutex_take(&s_reg_lock, RT_WAITING_FOREVER);
    for (i = 0; i < len; i++)
    {
        s_hold_regs[REG_CMD_START + index + i] = ptr[index + i];
        vals[i] = ptr[index + i];
    }
    rt_mutex_release(&s_reg_lock);

    hook = s_write_hook;
    if (hook != RT_NULL)
    {
        for (i = 0; i < len; i++)
        {
            hook((rt_uint16_t)(REG_CMD_START + index + i), vals[i]);
        }
    }
    return 0;
}

static int mb_param_set(int index, int len, void *buf, int bufsz)
{
    rt_uint16_t *ptr = (rt_uint16_t *)buf;
    int i;

    (void)bufsz;
    if ((index < 0) || (len <= 0) ||
        ((index + len) > (int)(REG_PARAM_END - REG_PARAM_START + 1U)))
    {
        return -AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }

    /* 再校验一次，防止将来绕过 addr_check 直接调用 */
    for (i = 0; i < len; i++)
    {
        rt_uint16_t addr = (rt_uint16_t)(REG_PARAM_START + index + i);
        if (!mb_is_writable_addr(addr))
        {
            return -AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
        }
        if (!drv_param_value_ok(addr, (int16_t)ptr[index + i]))
        {
            return -MB_EXC_WRITE_FAIL;
        }
    }

    rt_mutex_take(&s_reg_lock, RT_WAITING_FOREVER);
    for (i = 0; i < len; i++)
    {
        s_hold_regs[REG_PARAM_START + index + i] = ptr[index + i];
    }
    rt_mutex_release(&s_reg_lock);
    return 0;
}

/* 0x03 / 0x10 地址、数量、参数值统一校验 */
static int mb_addr_check(agile_modbus_t *ctx, struct agile_modbus_slave_info *info)
{
    int function = info->sft->function;
    int addr = info->address;
    int nb = info->nb;
    int i;

    (void)ctx;
    s_diag.last_function = (rt_uint8_t)function;
    s_diag.last_addr = (rt_uint32_t)addr;

    if ((function != MB_FUNC_READ_HOLDING) &&
        (function != MB_FUNC_WRITE_MULTIPLE))
    {
        s_diag.rx_func_error_count++;
        mb_diag_note_error(-AGILE_MODBUS_EXCEPTION_ILLEGAL_FUNCTION);
        return -AGILE_MODBUS_EXCEPTION_ILLEGAL_FUNCTION;
    }

    if ((nb < 1) || (nb > (int)MB_MAX_REG_PER_FRAME) ||
        (addr < 0) || ((addr + nb) > (int)MB_REG_COUNT))
    {
        s_diag.rx_addr_error_count++;
        mb_diag_note_error(-AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS);
        return -AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }

    if (function == MB_FUNC_READ_HOLDING)
    {
        return 0;
    }

    if (info->buf == RT_NULL)
    {
        s_diag.rx_addr_error_count++;
        mb_diag_note_error(-AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS);
        return -AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
    }

    for (i = 0; i < nb; i++)
    {
        rt_uint16_t a = (rt_uint16_t)(addr + i);
        rt_uint16_t v = agile_modbus_slave_register_get(info->buf, i);

        s_diag.last_addr = a;
        s_diag.last_value = v;

        if (!mb_is_writable_addr(a))
        {
            s_diag.rx_addr_error_count++;
            mb_diag_note_error(-AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS);
            return -AGILE_MODBUS_EXCEPTION_ILLEGAL_DATA_ADDRESS;
        }

        if (mb_is_param_area(a) && !drv_param_value_ok(a, (int16_t)v))
        {
            s_diag.rx_param_error_count++;
            mb_diag_note_error(-MB_EXC_WRITE_FAIL);
            return -MB_EXC_WRITE_FAIL;
        }
    }

    return 0;
}

static int mb_done_cb(agile_modbus_t *ctx, struct agile_modbus_slave_info *info, int ret)
{
    (void)ctx;
    (void)info;
    s_diag.last_result = ret;
    return 0;
}

/* 三段保持寄存器映射 */
static const agile_modbus_slave_util_map_t s_register_maps[] =
{
    { (int)REG_STATUS_START, (int)REG_STATUS_END, mb_status_get, RT_NULL },
    { (int)REG_CMD_START,    (int)REG_CMD_END,    mb_cmd_get,    mb_cmd_set },
    { (int)REG_PARAM_START,  (int)REG_REG_AREA_END, mb_param_get, mb_param_set },
};

/* ------------------------- 收帧相关 ------------------------- */
static rt_err_t mb_uart_rx_ind(rt_device_t dev, rt_size_t size)
{
    (void)dev;
    (void)size;
    rt_sem_release(&g_rx_sem);
    return RT_EOK;
}

static void mb_flush_rx(void)
{
    rt_uint8_t tmp[64];
    rt_ssize_t left = rt_device_read(s_uart, -1, tmp, sizeof(tmp));

    while (left > 0)
    {
        left = rt_device_read(s_uart, -1, tmp, sizeof(tmp));
    }
}

static void mb_frame_process(int len)
{
    int send_len;
    rt_ssize_t wlen;

    if (len < 4)
    {
        return;
    }

    /* 进入处理前就置忙，避免 S3 命令刚写进寄存器时外部误以为发送已结束 */
    s_tx_busy = 1U;
    s_diag.rx_frame_count++;

    mb_flush_rx();

    /* 先清发送缓冲：slave_util 跨未映射空洞读取时会直接跳过，
     * 响应里这些字节要像裸机 holding_reg 空洞一样保持 0，不能残留上一帧数据。 */
    rt_memset(g_send_buf, 0, sizeof(g_send_buf));

    send_len = agile_modbus_slave_handle(
        &g_ctx_rtu._ctx, len, 1, agile_modbus_slave_util_callback,
        &s_slave_util, RT_NULL);

    if (send_len > 0)
    {
        wlen = rt_device_write(s_uart, -1, g_ctx_rtu._ctx.send_buf, send_len);
        if (wlen == (rt_ssize_t)send_len)
        {
            s_diag.tx_response_count++;
        }
        else
        {
            LOG_E("uart write %d/%d failed", (int)wlen, send_len);
        }

        /* 9600bps 下收尾约 1~2 字节时间；等 TC 不可得时 3ms 与旧版一致 */
        rt_thread_mdelay(3);
        mb_flush_rx();
    }
    else if (send_len < 0)
    {
        s_diag.rx_crc_error_count++;
        s_diag.last_result = send_len;
    }

    s_tx_busy = 0U;
}

static void mb_sem_drain(void)
{
    while (rt_sem_take(&g_rx_sem, 0) == RT_EOK)
    {
    }
}

static rt_uint8_t mb_wait_first_byte(void)
{
    rt_uint8_t ch;

    while (1)
    {
        if (rt_device_read(s_uart, -1, &ch, 1) == 1)
        {
            return ch;
        }

        mb_sem_drain();

        if (rt_device_read(s_uart, -1, &ch, 1) == 1)
        {
            return ch;
        }

        rt_sem_take(&g_rx_sem, RT_WAITING_FOREVER);
    }
}

static void mb_thread_entry(void *parameter)
{
    rt_uint8_t ch;
    int frame_len;

    (void)parameter;

    while (1)
    {
        g_read_buf[0] = mb_wait_first_byte();
        frame_len = 1;

        while (frame_len < (int)sizeof(g_read_buf))
        {
            if (rt_device_read(s_uart, -1, &ch, 1) == 1)
            {
                g_read_buf[frame_len++] = ch;
                continue;
            }

            mb_sem_drain();
            if (rt_device_read(s_uart, -1, &ch, 1) == 1)
            {
                g_read_buf[frame_len++] = ch;
                continue;
            }

            if (rt_sem_take(&g_rx_sem, MB_FRAME_TIMEOUT_TICK) != RT_EOK)
            {
                break;
            }
        }

        mb_frame_process(frame_len);
    }
}

/* ------------------------- 应用层接口 ------------------------- */
static rt_bool_t mb_lock_ready(void)
{
    return s_reg_lock_inited;
}

int mb_slave_set_block(rt_uint16_t start_addr,
                       const rt_uint16_t *values, rt_uint16_t num)
{
    rt_uint32_t i;

    if ((values == RT_NULL) || (num == 0U) || !mb_lock_ready() ||
        ((rt_uint32_t)start_addr + num > MB_REG_COUNT))
    {
        return -1;
    }

    rt_mutex_take(&s_reg_lock, RT_WAITING_FOREVER);
    for (i = 0U; i < num; i++)
    {
        s_hold_regs[start_addr + i] = values[i];
    }
    rt_mutex_release(&s_reg_lock);
    return 0;
}

int mb_slave_set_status_block(rt_uint16_t start_addr,
                              const rt_uint16_t *values, rt_uint16_t num)
{
    if ((num == 0U) || (values == RT_NULL) ||
        (start_addr < REG_STATUS_START) ||
        ((rt_uint32_t)start_addr + num - 1U > REG_STATUS_END))
    {
        return -1;
    }
    return mb_slave_set_block(start_addr, values, num);
}

int mb_slave_set_status(rt_uint16_t addr, rt_uint16_t value)
{
    if (!mb_is_status_addr(addr) && !mb_is_param_area(addr))
    {
        return -1;
    }
    return mb_slave_set_block(addr, &value, 1U);
}

int mb_slave_get_reg(rt_uint16_t addr, rt_uint16_t *value)
{
    if ((value == RT_NULL) || (addr >= MB_REG_COUNT) || !mb_lock_ready())
    {
        return -1;
    }

    rt_mutex_take(&s_reg_lock, RT_WAITING_FOREVER);
    *value = s_hold_regs[addr];
    rt_mutex_release(&s_reg_lock);
    return 0;
}

int mb_slave_get_cmd(rt_uint16_t addr, rt_uint16_t *value)
{
    if (!mb_is_cmd_addr(addr))
    {
        return -1;
    }
    return mb_slave_get_reg(addr, value);
}

int mb_slave_take_cmd(rt_uint16_t addr, rt_uint16_t *value)
{
    rt_uint16_t v;

    if ((value == RT_NULL) || !mb_is_cmd_addr(addr) || !mb_lock_ready())
    {
        return -1;
    }

    rt_mutex_take(&s_reg_lock, RT_WAITING_FOREVER);
    v = s_hold_regs[addr];
    if (v != 0U)
    {
        s_hold_regs[addr] = 0U;
    }
    rt_mutex_release(&s_reg_lock);

    *value = v;
    return (v != 0U) ? 0 : 1;
}

int mb_slave_clear_cmd(rt_uint16_t addr)
{
    if (!mb_is_cmd_addr(addr) || !mb_lock_ready())
    {
        return -1;
    }
    return mb_slave_set_block(addr, (const rt_uint16_t[]){ 0U }, 1U);
}

rt_bool_t mb_slave_is_tx_busy(void)
{
    return (s_tx_busy != 0U) ? RT_TRUE : RT_FALSE;
}

int mb_slave_get_diag(mb_diag_t *out)
{
    rt_base_t level;

    if (out == RT_NULL)
    {
        return -1;
    }

    level = rt_hw_interrupt_disable();
    rt_memcpy(out, &s_diag, sizeof(*out));
    rt_hw_interrupt_enable(level);
    return 0;
}

/* ------------------------- MSH 命令 ------------------------- */
static void mb_slave_cmd(int argc, char **argv)
{
    mb_diag_t d;
    rt_uint16_t v;
    int i;

    (void)argc;
    (void)argv;

    (void)mb_slave_get_diag(&d);

    rt_kprintf("== Modbus RTU slave ==\n");
    rt_kprintf("uart=%s baud=%d addr=%d tx_busy=%d\n",
               MB_UART_NAME, MB_UART_BAUDRATE, MB_SLAVE_ADDR,
               (int)mb_slave_is_tx_busy());
    rt_kprintf("rx=%u tx=%u crc_err=%u func_err=%u addr_err=%u param_err=%u last=%d\n",
               (unsigned int)d.rx_frame_count,
               (unsigned int)d.tx_response_count,
               (unsigned int)d.rx_crc_error_count,
               (unsigned int)d.rx_func_error_count,
               (unsigned int)d.rx_addr_error_count,
               (unsigned int)d.rx_param_error_count,
               (int)d.last_result);
    rt_kprintf("diag: func=0x%02X last_addr=%u last_value=%u\n",
               (unsigned int)d.last_function,
               (unsigned int)d.last_addr,
               (unsigned int)d.last_value);

    for (i = (int)REG_CMD_START; i <= (int)REG_CMD_END; i++)
    {
        if (mb_slave_get_reg((rt_uint16_t)i, &v) == 0)
        {
            rt_kprintf("CMD[%d]=%u ", i, (unsigned int)v);
        }
    }
    rt_kprintf("\n");
}
MSH_CMD_EXPORT(mb_slave_cmd, show modbus slave status);

/* ------------------------- 初始化 ------------------------- */
int mb_slave_init(void)
{
    rt_err_t ret;

    if (s_inited)
    {
        return 0;
    }

    if (!s_reg_lock_inited)
    {
        if (rt_mutex_init(&s_reg_lock, "mb_reg", RT_IPC_FLAG_PRIO) != RT_EOK)
        {
            LOG_E("mb reg mutex init failed");
            return -1;
        }
        s_reg_lock_inited = RT_TRUE;
    }

    rt_memset(s_hold_regs, 0, sizeof(s_hold_regs));
    rt_memset(&s_diag, 0, sizeof(s_diag));
    s_tx_busy = 0U;

    s_uart = rt_device_find(MB_UART_NAME);
    if (s_uart == RT_NULL)
    {
        LOG_E("device %s not found", MB_UART_NAME);
        return -1;
    }

    ret = rt_device_open(s_uart, RT_DEVICE_FLAG_INT_RX);
    if (ret != RT_EOK)
    {
        LOG_E("open %s failed: %d", MB_UART_NAME, ret);
        return -1;
    }

    {
        struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

        cfg.baud_rate = MB_UART_BAUDRATE;
        cfg.bufsz     = MB_RX_BUFSZ;
        cfg.data_bits = DATA_BITS_8;
        cfg.stop_bits = STOP_BITS_1;
        cfg.parity    = PARITY_NONE;

        if (rt_device_control(s_uart, RT_DEVICE_CTRL_CONFIG, &cfg) != RT_EOK)
        {
            LOG_E("config %s failed", MB_UART_NAME);
            return -1;
        }
    }

    rt_sem_init(&g_rx_sem, "mb_rx", 0, RT_IPC_FLAG_FIFO);

    agile_modbus_rtu_init(&g_ctx_rtu, g_send_buf, sizeof(g_send_buf),
                          g_read_buf, sizeof(g_read_buf));
    agile_modbus_set_slave(&g_ctx_rtu._ctx, MB_SLAVE_ADDR);

    rt_memset(&s_slave_util, 0, sizeof(s_slave_util));
    s_slave_util.tab_registers = s_register_maps;
    s_slave_util.nb_registers = (int)(sizeof(s_register_maps) / sizeof(s_register_maps[0]));
    s_slave_util.addr_check = mb_addr_check;
    s_slave_util.done = mb_done_cb;

    rt_device_set_rx_indicate(s_uart, mb_uart_rx_ind);
    rt_device_set_tx_complete(s_uart, RT_NULL);

    ret = rt_thread_init(&s_mb_thread,
                         "mb_rx",
                         mb_thread_entry,
                         RT_NULL,
                         s_mb_stack,
                         sizeof(s_mb_stack),
                         MB_THREAD_PRIO,
                         MB_THREAD_TICK);
    if (ret == RT_EOK)
    {
        ret = rt_thread_startup(&s_mb_thread);
    }
    if (ret != RT_EOK)
    {
        LOG_E("mb thread start failed: %d", ret);
        return -1;
    }

    s_inited = RT_TRUE;
    LOG_I("modbus slave started: %s %d 8N1 addr=%d", MB_UART_NAME,
          MB_UART_BAUDRATE, MB_SLAVE_ADDR);
    return 0;
}