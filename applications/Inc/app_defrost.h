#ifndef __APP_DEFROST_H__
#define __APP_DEFROST_H__

#include <stdint.h>
#include <stdbool.h>

#include "app_types.h"

typedef enum
{
    APP_DEFROST_IDLE = 0,
    APP_DEFROST_RUNNING,
    APP_DEFROST_DONE
} app_defrost_state_t;

void                app_defrost_init(void);
bool                app_defrost_check_enter(void);  /* 制热 RUN 里每 10ms 调，内部计 E1~E4 */
void                app_defrost_reset_enter(void);  /* 离开制热 RUN 调，清进入计时 */
void                app_defrost_start(void);
app_defrost_state_t app_defrost_tick_10ms(void);
void                app_defrost_abort(void);

#endif /* __APP_DEFROST_H__ */