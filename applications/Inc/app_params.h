#ifndef __APP_PARAMS_H__
#define __APP_PARAMS_H__

#include <stdint.h>
#include <stdbool.h>

#include "app_types.h"
#include "drv_param.h"

void    app_params_init(void);
int16_t app_param_get_int16(param_id_t id);
void    app_param_set_int16(param_id_t id, int16_t value);
bool    app_params_is_dirty(void);
void    app_params_tick_1s(void);
void    app_params_save_now(void);
void    app_params_restore_default(void);

#endif /* __APP_PARAMS_H__ */