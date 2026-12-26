#include "app_task.h"
#include "app_config.h"
#include "app_log.h"
#include "app_params.h"
#include "app_sensor.h"
#include "app_io.h"
#include "app_protect.h"
#include "app_defrost.h"
#include "app_control.h"
#include "app_modbus.h"
#include "app_eev.h"

#include "drv_flash.h"
#include "drv_relay.h"
#include "drv_pwm.h"
#include "drv_eev.h"
#include "drv_adc.h"
#include "drv_flow.h"
#include "drv_dog.h"
#include "mb_slave.h"

#define APP_WORK_THREAD_STACK_SIZE  2048
#define APP_WORK_THREAD_PRIO        12
#define APP_WORK_THREAD_TICK        10

static struct rt_event s_app_event;
static struct rt_timer s_timer_10ms;
static struct rt_timer s_timer_1s;
static struct rt_thread s_work_thread;
/* 栈起始地址必须按 RT_ALIGN_SIZE 对齐（Cortex-M 异常入栈要求 8 字节对齐） */
rt_align(RT_ALIGN_SIZE) static rt_uint8_t s_work_stack[APP_WORK_THREAD_STACK_SIZE];
static rt_bool_t s_event_ready = RT_FALSE;

/* 软定时器回调：只投递事件，不在定时器线程里跑业务 */
static void app_timer_10ms_cb(void *parameter)
{
    (void)parameter;
    (void)rt_event_send(&s_app_event, APP_EVT_TICK_10MS);
}

static void app_timer_1s_cb(void *parameter)
{
    (void)parameter;
    (void)rt_event_send(&s_app_event, APP_EVT_TICK_1S);
}

void app_task_post_event(rt_uint32_t event)
{
    if (s_event_ready)
    {
        (void)rt_event_send(&s_app_event, event);
    }
}

/* 应用工作线程：所有业务状态机和驱动读写都在这一个线程里串行执行，
 * 避免控制状态机/Modbus 桥/看门狗之间并发访问业务静态变量。 */
static void app_work_thread_entry(void *parameter)
{
    rt_uint32_t recved;

    (void)parameter;

    while (1)
    {
        recved = 0;
        if (rt_event_recv(&s_app_event, APP_EVT_ALL,
                          RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                          RT_WAITING_FOREVER, &recved) != RT_EOK)
        {
            continue;
        }

        /* Modbus 命令写钩子事件：立即处理 S0~S5（邮箱在 app_modbus 内） */
        if ((recved & APP_EVT_MODBUS_CMD) != 0U)
        {
            app_modbus_handle_cmds();
        }

        /* 10ms 节拍：顺序与裸机 app_task_on_tick_10ms 完全一致，
         * 前面先做 modbus 轮询（与裸机主循环 app_modbus_poll 在 tick 前一致）。 */
        if ((recved & APP_EVT_TICK_10MS) != 0U)
        {
            app_modbus_poll();

            app_sensor_tick_10ms();
            app_protect_tick_10ms(app_control_mode());
            app_control_tick_10ms();
            app_io_tick_10ms();

            if (app_protect_is_fault() == false)
            {
                app_eev_tick_10ms(app_control_mode(),
                                  app_io_comp_is_on(),
                                  app_control_phase() == APP_PH_DEFROST);
            }
        }

        /* 1s 节拍：流量读取 + 参数防抖落盘 + 喂狗 */
        if ((recved & APP_EVT_TICK_1S) != 0U)
        {
            app_sensor_flow_tick_1s();
            app_params_tick_1s();
            drv_dog_feed();
        }
    }
}

void app_task_init(void)
{
    int ret;
    rt_err_t rr;

    /* 1. 应用日志线程/消息队列最先起，后面初始化失败也能打日志 */
    app_log_init();

    /* 2. 事件对象先初始化，Modbus 写钩子/软定时器都要用 */
    if (rt_event_init(&s_app_event,"app_evt",RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        rt_kprintf("[app] event init failed\n");
        return;
    }
    s_event_ready = RT_TRUE;

    /* 3. 软定时器：10ms/1s，只在回调里发事件，不占硬件定时器 */
    rt_timer_init(&s_timer_10ms, "app_t10", app_timer_10ms_cb, RT_NULL,
                  rt_tick_from_millisecond(APP_TICK_MS),
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);
    rt_timer_init(&s_timer_1s, "app_t1s", app_timer_1s_cb, RT_NULL,
                  rt_tick_from_millisecond(1000),
                  RT_TIMER_FLAG_PERIODIC | RT_TIMER_FLAG_SOFT_TIMER);

    /* 4. 驱动层初始化（顺序：Flash→继电器→PWM→EEV→ADC→流量） */
    ret = drv_flash_init();
    if ((ret != RT_EOK) && (ret != DRV_FLASH_EMPTY))
    {
        app_log_printf("[app] drv_flash_init ret=%d\n", ret);
    }

    ret = drv_relay_init();
    if (ret != RT_EOK)
    {
        app_log_printf("[app] drv_relay_init ret=%d\n", ret);
    }

    ret = drv_pwm_init();
    if (ret != RT_EOK)
    {
        app_log_printf("[app] drv_pwm_init ret=%d\n", ret);
    }

    ret = drv_eev_init();
    if (ret != RT_EOK)
    {
        app_log_printf("[app] drv_eev_init ret=%d\n", ret);
    }

    ret = drv_adc_init();
    if (ret != RT_EOK)
    {
        app_log_printf("[app] drv_adc_init ret=%d\n", ret);
    }

    ret = drv_flow_init();
    if (ret != RT_EOK)
    {
        app_log_printf("[app] drv_flow_init ret=%d\n", ret);
    }

    /* 5. 应用层设备句柄/参数/传感器/保护/化霜/控制/EEV */
    (void)app_io_init();               /* 打开 pump_pwm/fan_pwm/eev，失败时各接口安全返回 */
    app_params_init();                 /* Flash 参数拷贝到 RAM 快照 */
    app_sensor_init();                 /* 打开 temp_adc/flow，下发 P11 温度补偿 */
    app_protect_init();
    app_defrost_init();
    app_control_init();
    app_eev_init();

    /* 6. Modbus：先建应用邮箱+写钩子，再启动 mb_slave，最后推参数/状态镜像 */
    app_modbus_ipc_init();
    ret = mb_slave_init();
    if (ret != 0)
    {
        app_log_printf("[app] mb_slave_init ret=%d\n", ret);
    }
    app_modbus_init();

    /* 7. 上电安全输出：压机/风机停、四通阀 HEAT、水泵按 S3 默认 50% 启动 */
    app_io_safe_init((uint8_t)APP_PUMP_DUTY_DEFAULT);

    /* 8. EEV 归零（异步，归零完成后 app_io_tick_10ms 自动补 350P） */
    app_io_eev_home();

    /* 9. 上线前先刷一遍状态区，主机上电即可读 */
    app_modbus_refresh_status();

    /* 10. 启动独立看门狗（典型超时 26.2s，之后 1s 喂一次） */
    ret = drv_dog_init();
    if (ret != DRV_DOG_OK)
    {
        app_log_printf("[app] drv_dog_init ret=%d\n", ret);
    }
    drv_dog_feed();

    /* 11. 启动应用工作线程和 10ms/1s 软定时器 */
    rr = rt_thread_init(&s_work_thread, "app_work", app_work_thread_entry, RT_NULL,
                        s_work_stack, sizeof(s_work_stack),
                        APP_WORK_THREAD_PRIO, APP_WORK_THREAD_TICK);
    if (rr == RT_EOK)
    {
        rr = rt_thread_startup(&s_work_thread);
    }
    if (rr != RT_EOK)
    {
        app_log_printf("[app] work thread start failed: %d\n", rr);
        return;
    }

    rr = rt_timer_start(&s_timer_10ms);
    if (rr != RT_EOK)
    {
        app_log_printf("[app] timer_10ms start failed: %d\n", rr);
    }
    rr = rt_timer_start(&s_timer_1s);
    if (rr != RT_EOK)
    {
        app_log_printf("[app] timer_1s start failed: %d\n", rr);
    }

    app_log_printf("[app] chiller app started: tset=%d, pump_default=%u, p11=%d\n",
                   (int)app_control_get_setpoint(),
                   (unsigned)APP_PUMP_DUTY_DEFAULT,
                   (int)app_param_get_int16(PARAM_ID_P11));
}