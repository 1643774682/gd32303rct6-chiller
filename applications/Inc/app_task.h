#ifndef __APP_TASK_H__
#define __APP_TASK_H__

#include <rtthread.h>

/* 应用事件位：软定时器/Modbus 写钩子只投递事件，实际业务在应用工作线程执行 */
#define APP_EVT_TICK_10MS       (1UL << 0)
#define APP_EVT_TICK_1S         (1UL << 1)
#define APP_EVT_MODBUS_CMD      (1UL << 2)
#define APP_EVT_ALL             (APP_EVT_TICK_10MS | APP_EVT_TICK_1S | APP_EVT_MODBUS_CMD)

/* 非阻塞投递事件（供 app_modbus 写钩子调用；可在中断上下文安全调用） */
void app_task_post_event(rt_uint32_t event);

/* 初始化全部驱动和业务模块，然后启动工作线程与 10ms/1s 软定时器 */
void app_task_init(void);

#endif /* __APP_TASK_H__ */