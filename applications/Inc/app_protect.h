#ifndef __APP_PROTECT_H__
#define __APP_PROTECT_H__

#include <stdint.h>
#include <stdbool.h>

#include "app_types.h"

/* 故障类型 */
typedef enum
{
    APP_FAULT_NONE = 0,
    APP_FAULT_EXHAUST_HIGH,       /* C15 bit0 排气过高 */
    APP_FAULT_ENV_HIGH,           /* C15 bit1 环境过高 */
    APP_FAULT_ENV_LOW,            /* C15 bit2 环境过低 */
    APP_FAULT_FLOW,               /* C15 bit3 水流故障 */
    APP_FAULT_WATER_HIGH,         /* C15 bit4 进水过高 */
    APP_FAULT_WATER_LOW,          /* C15 bit5 进水过低 */
    APP_FAULT_SENSOR_INLET,       /* C14 bit0 进水传感器 */
    APP_FAULT_SENSOR_EXHAUST,     /* C14 bit1 排气传感器 */
    APP_FAULT_SENSOR_ENV,         /* C14 bit2 环境传感器 */
    APP_FAULT_MAX
} app_fault_t;

void        app_protect_init(void);
void        app_protect_tick_10ms(app_mode_t mode);
bool        app_protect_is_fault(void);
bool        app_protect_flow_gate_passed(void);
uint16_t    app_protect_sensor_bits(void);
uint16_t    app_protect_system_bits(void);
app_fault_t app_protect_first_fault(void);

#endif /* __APP_PROTECT_H__ */