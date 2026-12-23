#ifndef __APP_LOG_H__
#define __APP_LOG_H__

#include <rtthread.h>

/* 应用日志：业务线程不直接调用 rt_kprintf，而是把格式化后的短消息
 * 投递到消息队列，由低优先级日志线程统一输出，避免阻塞 10ms 控制节拍。 */
void app_log_init(void);
void app_log_printf(const char *fmt, ...);

#endif /* __APP_LOG_H__ */