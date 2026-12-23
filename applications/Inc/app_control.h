#ifndef __APP_CONTROL_H__
#define __APP_CONTROL_H__

#include <stdint.h>
#include <stdbool.h>

#include "app_types.h"

/* 阶段定义 */
typedef enum
{
    APP_PH_STANDBY = 0,      /* 待机：上电/停止完成,C04=0 */
    APP_PH_STOP_BALANCE,     /* 停止流程：压缩机停后等,120s 四通阀待失电 */
    APP_PH_STOP_HOLD,        /* 到温停机后的 90s 最小停机 */
    APP_PH_IDLE,             /* 制冷/制热待机：5min 同模式重判，C04=3/4 */
    APP_PH_SW_BALANCE,       /* 换向平衡 120s：四通阀保持原位 */
    APP_PH_VALVE_SETTLE,     /* 四通阀动作后 90s */
    APP_PH_START_FAN,        /* 风机先转 5s */
    APP_PH_RUN,              /* 压缩机运行，C04=1/2 */
    APP_PH_DEFROST           /* 化霜（制热独占子状态） */
} app_phase_t;

void app_control_init(void);
void app_control_tick_10ms(void);

void app_control_on_power(bool on);             /* S0：true=启动，false=停止 */
void app_control_on_setpoint(int16_t tset);     /* S1：设定温度，单位 0.1℃ */

app_mode_t  app_control_mode(void);
app_phase_t app_control_phase(void);
uint8_t     app_control_status_c04(void);
bool        app_control_is_running(void);
int16_t     app_control_get_setpoint(void);

void app_control_force_off(void);               /* 故障/断电：立即全停 */

#endif /* __APP_CONTROL_H__ */