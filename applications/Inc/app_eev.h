#ifndef __APP_EEV_H__
#define __APP_EEV_H__

#include <stdint.h>
#include <stdbool.h>

#include "app_types.h"

void app_eev_init(void);
void app_eev_tick_10ms(app_mode_t mode, bool comp_on, bool defrost);

#endif /* __APP_EEV_H__ */