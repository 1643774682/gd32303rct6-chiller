#ifndef __APP_IO_H__
#define __APP_IO_H__

#include <stdint.h>
#include <stdbool.h>

#include "app_types.h"

int        app_io_init(void);                         /* 查找/打开 RT 设备句柄 */
void       app_io_comp_set(bool on);
bool       app_io_comp_is_on(void);
void       app_io_fan_set(bool on);
bool       app_io_fan_is_on(void);
void       app_io_valve_set(app_mode_t mode);         /* COOL=得电, HEAT=失电 */
app_mode_t app_io_valve_readback(void);
void       app_io_eev_set(uint16_t open_0p1p);        /* 3500 = 350.0P */
void       app_io_eev_set_p(float open_p);            /* 物理量接口，350.0f = 350P */
void       app_io_eev_stop(void);
void       app_io_eev_home(void);
bool       app_io_eev_is_moving(void);
bool       app_io_eev_is_ready(void);
uint16_t   app_io_eev_position(void);
void       app_io_pump_start(uint8_t duty_percent);
void       app_io_pump_stop(void);
bool       app_io_pump_is_on(void);
uint8_t    app_io_pump_get_duty(void);               /* 读PWM驱动实际转速，停泵返回0 */
void       app_io_ozone_set(bool on);
bool       app_io_ozone_is_on(void);

void       app_io_safe_init(uint8_t pump_duty);
void       app_io_tick_10ms(void);

#endif /* __APP_IO_H__ */