#ifndef __APP_PROTECT_H__
#define __APP_PROTECT_H__

#include <stdint.h>
#include <stdbool.h>

#include "app_types.h"

/* 故障类型 */
typedef enum
{
    APP_FAULT_NONE = 0,
    APP_FAULT_EXHAUST_HIGH,           /* C10 bit0 排气过高 */
    APP_FAULT_FLOW,                   /* C10 bit3 水流量故障 */
    APP_FAULT_ENV_HIGH,               /* C10 bit9 环境过高 */
    APP_FAULT_ENV_LOW,                /* C10 bit9 环境过低（与过高共用 bit9） */
    APP_FAULT_WATER_HIGH,             /* 内部保护：进水>=P05，保留逻辑但 C10 bit4 固定 0 */
    APP_FAULT_WATER_LOW,              /* 内部保护：进水<P06，保留逻辑但 C10 bit5 固定 0 */
    APP_FAULT_SENSOR_ENV,             /* C09 bit0 环境传感器 */
    APP_FAULT_SENSOR_OUTLET,          /* C09 bit1 出水传感器 */
    APP_FAULT_SENSOR_INLET,           /* C09 bit2 进水传感器 */
    APP_FAULT_SENSOR_AFTER_VALVE,     /* C09 bit3 阀后（内部盘管）传感器 */
    APP_FAULT_SENSOR_EXHAUST,         /* C09 bit4 排气传感器 */
    APP_FAULT_SENSOR_BEFORE_VALVE,    /* C09 bit5 阀前（室外盘管）传感器 */
    APP_FAULT_SENSOR_RETURN,          /* C09 bit6 回气（吸气）传感器 */
    APP_FAULT_MAX
} app_fault_t;

void        app_protect_init(void);
void        app_protect_tick_10ms(app_mode_t mode);
bool        app_protect_is_fault(void);
bool        app_protect_flow_gate_passed(void);
uint16_t    app_protect_sensor_bits(void);    /* C09 传感器故障位 */
uint16_t    app_protect_system_bits(void);    /* C10 系统故障位 */
app_fault_t app_protect_first_fault(void);

#endif /* __APP_PROTECT_H__ */