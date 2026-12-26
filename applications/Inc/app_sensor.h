#ifndef __APP_SENSOR_H__
#define __APP_SENSOR_H__

#include <stdint.h>
#include <stdbool.h>

#include "app_types.h"

/* 温度逻辑通道：顺序必须与 drv_adc.h 的 drv_adc_channel_t 完全一致。
 * 实际接线：T1 阀后 / T2 进水 / T3 排气 / T4 阀前 / T5 回气 / T6 预留 / T7 环境 / T8 出水 */
typedef enum
{
    APP_SENSOR_EXHAUST = 0,      /* 排气温度 T3 */
    APP_SENSOR_RETURN,           /* 回气温度 T5 */
    APP_SENSOR_BEFORE_VALVE,     /* 阀前温度 T4 */
    APP_SENSOR_AFTER_VALVE,      /* 阀后温度 T1 */
    APP_SENSOR_INLET,            /* 进水温度 T2 */
    APP_SENSOR_OUTLET,           /* 出水温度 T8 */
    APP_SENSOR_ENV,              /* 环境温度 T7 */
    APP_SENSOR_RESERVED,         /* 预留 T6 */
    APP_SENSOR_MAX
} app_sensor_ch_t;

void     app_sensor_init(void);
void     app_sensor_reapply_params(void);   /* 重新下发 P11 温度补偿，不重开设备 */
void     app_sensor_tick_10ms(void);
int16_t  app_sensor_get(app_sensor_ch_t ch);
bool     app_sensor_is_valid(app_sensor_ch_t ch);
int16_t  app_sensor_water_in(void);
uint16_t app_sensor_flow_0p1lpm(void);
void     app_sensor_flow_tick_1s(void);

#endif /* __APP_SENSOR_H__ */