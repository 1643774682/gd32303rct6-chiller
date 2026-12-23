#include "app_log.h"

#include <stdarg.h>

#define APP_LOG_THREAD_STACK_SIZE   768
#define APP_LOG_THREAD_PRIO         26
#define APP_LOG_THREAD_TICK         10

#define APP_LOG_MSG_SIZE            64
#define APP_LOG_POOL_SIZE           1024

static struct rt_messagequeue s_log_mq;
static rt_uint8_t s_log_pool[APP_LOG_POOL_SIZE];
static struct rt_thread s_log_thread;
rt_align(RT_ALIGN_SIZE) static rt_uint8_t s_log_stack[APP_LOG_THREAD_STACK_SIZE];
static rt_bool_t s_log_inited = RT_FALSE;

static void app_log_thread_entry(void *parameter)
{
    char msg[APP_LOG_MSG_SIZE];

    (void)parameter;

    while (1)
    {
        rt_memset(msg, 0, sizeof(msg));
        if (rt_mq_recv(&s_log_mq, msg, sizeof(msg), RT_WAITING_FOREVER) >= 0)
        {
            msg[sizeof(msg) - 1U] = '\0';
            rt_kprintf("%s", msg);
        }
    }
}

void app_log_init(void)
{
    if (s_log_inited)
    {
        return;
    }

    /* RT-Thread 5.3 rt_mq_init 参数顺序：msg_size 在前，pool_size 在后 */
    if (rt_mq_init(&s_log_mq, "app_log", s_log_pool,
                   APP_LOG_MSG_SIZE, sizeof(s_log_pool),
                   RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        rt_kprintf("[app] log mq init failed\n");
        return;
    }

    if (rt_thread_init(&s_log_thread, "app_log", app_log_thread_entry, RT_NULL,
                       s_log_stack, sizeof(s_log_stack),
                       APP_LOG_THREAD_PRIO, APP_LOG_THREAD_TICK) != RT_EOK)
    {
        rt_kprintf("[app] log thread init failed\n");
        return;
    }
    if (rt_thread_startup(&s_log_thread) != RT_EOK)
    {
        rt_kprintf("[app] log thread start failed\n");
        return;
    }

    s_log_inited = RT_TRUE;
}

void app_log_printf(const char *fmt, ...)
{
    char msg[APP_LOG_MSG_SIZE];
    va_list args;
    int len;

    if ((fmt == RT_NULL) || !s_log_inited)
    {
        return;
    }

    va_start(args, fmt);
    len = rt_vsnprintf(msg, sizeof(msg), fmt, args);
    va_end(args);

    if (len <= 0)
    {
        return;
    }
    if (len >= (int)sizeof(msg))
    {
        len = (int)sizeof(msg) - 1;
    }

    /* 非阻塞投递；队列满时丢弃本条，绝不阻塞 10ms 控制线程 */
    (void)rt_mq_send(&s_log_mq, msg, (rt_size_t)(len + 1));
}