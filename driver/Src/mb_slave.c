#include "mb_slave.h"



//设备头文件
#include <rtdevice.h>



//agile_modbus头文件
#include <agile_modbus.h>
#include <agile_modbus_rtu.h>
#include <agile_modbus_slave_util.h>

#define DBG_TAG    "mb"
#define DBG_LVL    DBG_LOG
#include <rtdbg.h>



#define MB_THREAD_STACK_SIZE   1024                                             //接收线程栈空间1024字节
#define MB_THREAD_PRIO         25      /* 低于 tshell(20),保证 msh 不被饿死 */
#define MB_THREAD_TICK         10

#define MB_RX_BUFSZ            256     /* 接收缓冲,也作为 ctx->read_buf 直接喂库 */

#define MB_REG_NUM             10      /* 占位保持寄存器:地址 0x0000~0x0009 */

/* ------------------------- 全局对象 ------------------------- */
static rt_device_t   s_uart = RT_NULL;
static struct rt_semaphore g_rx_sem;    /* 中断只 post,线程只 wait,永远不死锁 */

/* 占位保持寄存器:寄存器表方案(状态区/命令区/参数区)确定后替换 */
static volatile uint16_t g_hold_regs[MB_REG_NUM];

static struct rt_thread s_mb_thread;
static rt_uint8_t  s_mb_stack[MB_THREAD_STACK_SIZE];

static rt_uint8_t  g_read_buf[MB_RX_BUFSZ];     
static rt_uint8_t  g_send_buf[MB_RX_BUFSZ];

static agile_modbus_rtu_t g_ctx_rtu;
static agile_modbus_slave_util_t _slave_util = {0};

//msh命令
static void mb_slave_cmd(int argc, char **argv)
{
    int i;
    (void)argc; (void)argv;

    rt_kprintf("== Modbus RTU slave ==\n");
    rt_kprintf("dev=%s baud=%d addr=%d\n",MB_UART_NAME,MB_UART_BAUDRATE,MB_SLAVE_ADDR);
    rt_kprintf("hold regs %d (0x0000~0x%04X):\n",MB_REG_NUM,MB_REG_NUM - 1);
    for (i = 0; i < MB_REG_NUM; i++)
        rt_kprintf("[%d]=%d ",i,g_hold_regs[i]);
    rt_kprintf("\n");
}
MSH_CMD_EXPORT(mb_slave_cmd,show modbus slave status);

/* --------------------- slave_util 读写回调 --------------------- */

/* get 回调:把本段寄存器按地址序拷进 buf,返回 0 */
static int mb_get_regs(void *buf, int bufsz)
{
    uint16_t *dst = (uint16_t *)buf;
    int i;

    (void)bufsz;
    for (i = 0; i < MB_REG_NUM; i++)
        dst[i] = g_hold_regs[i];

    return 0;
}

/* set 回调:库先把新值覆盖进 buf[index..index+len) 再交给我们 */
static int mb_set_regs(int index, int len, void *buf, int bufsz)
{
    uint16_t *ptr = (uint16_t *)buf;
    int i;

    (void)bufsz;
    for (i = 0; i < len; i++)
        g_hold_regs[index + i] = ptr[index + i];

    return 0;
}

/* 占位 map:0x0000~0x0009 十个可读写保持寄存器 */
static const agile_modbus_slave_util_map_t _register_maps[] =
{
    { 0x0000, 0x0009, mb_get_regs, mb_set_regs },
};

/* ------------------------- 收帧相关 ------------------------- */

/* 串口 RX 回调:中断把数据写进 ringbuffer 后调用,这里只 post 信号量 */
static rt_err_t mb_uart_rx_ind(rt_device_t dev, rt_size_t size)
{
    (void)dev; (void)size;
    rt_sem_release(&g_rx_sem);
    return RT_EOK;
}

/* 半双工 485 会回读自己发出的字节,回复发完要清接收缓冲,防止残余拼进下一帧 */
static void mb_flush_rx(void)
{
    rt_uint8_t tmp[64];
    rt_size_t  left = rt_device_read(s_uart, -1, tmp, sizeof(tmp));
    while (left > 0)
        left = rt_device_read(s_uart, -1, tmp, sizeof(tmp));
}

static void mb_frame_process(int len)
{
    int send_len;
    int wlen;

    //最短 RTU 请求帧 4 字节(地址+功能码+2字节CRC),更短的直接丢
    if(len < 4)
        return;

    //发送回复前先清接收缓冲:防止总线残余字节被拼进下一帧
    mb_flush_rx();

    //调试日志:收到的帧长度
    LOG_D("mb rx len=%d", len);

    send_len = agile_modbus_slave_handle(
        &g_ctx_rtu._ctx,len,0,agile_modbus_slave_util_callback,
        &_slave_util,RT_NULL
    );

    //调试日志:协议栈返回值(>0=生成回复的字节数,<=0=未回复)
    LOG_D("handle ret=%d",send_len);

    if(send_len > 0)
    {
        wlen = rt_device_write(s_uart,-1,g_ctx_rtu._ctx.send_buf,send_len);

        //调试日志:实际写入串口的字节数
        LOG_D("write %d/%d bytes",wlen,send_len);

        //发送完等 echo 字节全部回到 RX 再清一次,防止自激
        //9600 下 1 字节约 1.15ms,延时 3ms 足够最后 1 字节进 ringbuffer
        rt_thread_mdelay(3);
        mb_flush_rx();
    }
}

//清空信号量累积计数
//信号量只当"有新数据"的唤醒提示:ISR 每收 1 字节 release 一次,而线程是
//直接从 ringbuffer 读数据,读数据不消耗信号量,所以计数会累积变多。
//每次真正睡眠前必须清干净,否则 rt_sem_take 会立刻返回造成假唤醒空转
static void mb_sem_drain(void)
{
    while (rt_sem_take(&g_rx_sem, 0) == RT_EOK)
        ;
}

//阻塞等首字节,不占 CPU
static rt_uint8_t mb_wait_first_byte(void)
{
    rt_uint8_t ch;

    while (1)
    {
        //1. ringbuffer 有数据就直接取(覆盖"上次清 sem 期间刚到的")
        if (rt_device_read(s_uart, -1, &ch, 1) == 1)
            return ch;

        //2. 缓冲空了:清掉历史累积的通知,防止假唤醒空转
        mb_sem_drain();

        //3. 清 sem 期间可能又进了字节,再确认一次
        if (rt_device_read(s_uart, -1, &ch, 1) == 1)
            return ch;

        //4. 真没数据了:阻塞睡到 ISR release 为止
        rt_sem_take(&g_rx_sem, RT_WAITING_FOREVER);
    }
}

//Modbus读线程:首字节阻塞读 + 字符间 20ms 空闲超时判帧尾
//注意:本驱动用的是串口 V1 中断(RT_DEVICE_FLAG_INT_RX,每字节 RBNE 中断),
//没有开 IDLE 空闲中断(GD32 驱动里 IDLE 只在 DMA 模式下处理),所以帧尾
//完全由软件 20ms 字符间超时判定
static void mb_thread_entry(void *parameter)
{
    (void)parameter;

    rt_uint8_t ch;
    int frame_len = 0;

    while (1)
    {
        //首字节:阻塞等,不占 CPU
        g_read_buf[0] = mb_wait_first_byte();
        frame_len = 1;

        //收帧内后续字节:有就收,空了限时等,超时即帧尾
        while (frame_len < (int)sizeof(g_read_buf))
        {
            if (rt_device_read(s_uart, -1, &ch, 1) == 1)
            {
                g_read_buf[frame_len++] = ch;
                continue;
            }

            //缓冲空了:先清累积通知,再确认一次(防清 sem 期间刚到字节)
            mb_sem_drain();
            if (rt_device_read(s_uart, -1, &ch, 1) == 1)
            {
                g_read_buf[frame_len++] = ch;
                continue;
            }

            //限时等新字节:超时返回 -RT_ETIMEOUT(负值),!= RT_EOK 即帧尾
            if (rt_sem_take(&g_rx_sem, MB_FRAME_TIMEOUT_TICK) != RT_EOK)
                break;
        }

        mb_frame_process(frame_len);
    }
}





//初始化
int mb_slave_init(void)
{
    rt_err_t ret;

    //找串口
    s_uart = rt_device_find(MB_UART_NAME);
    if (s_uart == RT_NULL)
    {
        LOG_E("device %s not found",MB_UART_NAME);
        return -1;
    }

    //开串口
    ret = rt_device_open(s_uart,RT_DEVICE_FLAG_INT_RX);
    if (ret != RT_EOK)
    {
        LOG_E("open %s failed: %d", MB_UART_NAME, ret);
        return -1;
    }

    //配置参数
    {
        struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

        cfg.baud_rate = MB_UART_BAUDRATE;
        cfg.bufsz     = MB_RX_BUFSZ;
        cfg.data_bits = DATA_BITS_8;
        cfg.stop_bits = STOP_BITS_1;
        cfg.parity    = PARITY_NONE;

        if (rt_device_control(s_uart,RT_DEVICE_CTRL_CONFIG,&cfg) != RT_EOK)
        {
            LOG_E("config %s failed", MB_UART_NAME);
            return -1;
        }
    }

    //初始化信号量
    rt_sem_init(&g_rx_sem,"mb_rx",0,RT_IPC_FLAG_FIFO);

    //modbus协议栈上下文
    agile_modbus_rtu_init(&g_ctx_rtu,g_send_buf,sizeof(g_send_buf),g_read_buf,sizeof(g_read_buf));
    agile_modbus_set_slave(&g_ctx_rtu._ctx,MB_SLAVE_ADDR);

    //字段定义
    _slave_util.tab_bits            = RT_NULL;
    _slave_util.nb_bits             = 0;
    _slave_util.tab_input_bits      = RT_NULL;
    _slave_util.nb_input_bits       = 0;
    _slave_util.tab_registers       = (agile_modbus_slave_util_map_t *)_register_maps;
    _slave_util.nb_registers        = sizeof(_register_maps) / sizeof(_register_maps[0]);
    _slave_util.tab_input_registers = RT_NULL;
    _slave_util.nb_input_registers  = 0;
    _slave_util.addr_check          = RT_NULL;
    _slave_util.special_function    = RT_NULL;
    _slave_util.done                = RT_NULL;

    //注册RX回调并开中断
    rt_device_set_rx_indicate(s_uart,mb_uart_rx_ind);
    rt_device_set_tx_complete(s_uart,RT_NULL);

    //静态创建线程
    rt_thread_init(&s_mb_thread,
                   "mb_rx",
                   mb_thread_entry,
                   RT_NULL,
                   &s_mb_stack[0],
                   sizeof(s_mb_stack),
                   MB_THREAD_PRIO,
                   MB_THREAD_TICK);
    //启动线程
    rt_thread_startup(&s_mb_thread);
    return 0;
}