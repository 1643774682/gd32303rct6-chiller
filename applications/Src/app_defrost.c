#include "app_defrost.h"
#include "app_config.h"
#include "app_params.h"
#include "app_sensor.h"
#include "app_io.h"

typedef enum
{
    DF_IDLE = 0,        /* 未在化霜 */
    DF_PREPARE,         /* 0~60s：停压缩机/风机 → 30s 阀得电 → 60s 压缩机 */
    DF_RUN,             /* 化霜运行，等退出条件 */
    DF_EXIT             /* 0~70s：停压缩机 → 55s 阀失电 → 65s 风机 → 70s 压缩机 */
} df_phase_t;

static df_phase_t s_phase;
static uint32_t   s_ms;             /* 当前阶段已运行时间 */
static bool       s_valve_on;       /* 本阶段是否已经切过四通阀 */
static bool       s_fan_on;         /* 本阶段是否已经开过风机 */

static uint32_t   s_heat_total_ms;  /* 累计制热运行时间 */
static uint32_t   s_heat_cont_ms;   /* 连续制热运行时间 */
static uint32_t   s_e1_ms;          /* E1 持续计时 */
static uint32_t   s_e2_ms;          /* E2 持续计时 */
static uint32_t   s_e4_ms;          /* E4 持续计时 */
static bool       s_e3_ok;          /* E3 条件当前是否满足 */

/* 固定时间常量 */
#define DF_E12_CONFIRM_MS       (180000U)   /* E1/E2 持续 3min */
#define DF_E4_CONFIRM_MS        (30000U)    /* E4 持续 30s */
#define DF_CONT_HEAT_MS         (300000U)   /* E3 连续制热 5min */
#define DF_VALVE_ON_MS          (30000U)    /* 进入：30s 阀得电 */
#define DF_COMP_ON_MS           (60000U)    /* 进入：60s 压缩机启动 */
#define DF_VALVE_OFF_MS         (55000U)    /* 退出：55s 阀失电 */
#define DF_FAN_ON_MS            (65000U)    /* 退出：65s 风机启动 */
#define DF_COMP_RESTART_MS      (70000U)    /* 退出：70s 压缩机启动 */

void app_defrost_init(void)
{
    s_phase         = DF_IDLE;
    s_ms            = 0;
    s_valve_on      = false;
    s_fan_on        = false;
    s_heat_total_ms = 0;
    s_heat_cont_ms  = 0;
    s_e1_ms         = 0;
    s_e2_ms         = 0;
    s_e4_ms         = 0;
    s_e3_ok         = false;
}

bool app_defrost_check_enter(void)
{
    int16_t  env;
    int16_t  before;
    int16_t  p28;
    int16_t  p31;
    int16_t  p32;
    int16_t  p33;
    uint32_t total_need_ms;

    /* E3 的两个计时：只有在制热 RUN 里才会被调用，所以这里累加就是制热运行时间 */
    if (s_heat_total_ms < 0xFFFFFFFFU)
    {
        s_heat_total_ms += APP_TICK_MS;
    }
    if (s_heat_cont_ms < 0xFFFFFFFFU)
    {
        s_heat_cont_ms += APP_TICK_MS;
    }

    env    = app_sensor_get(APP_SENSOR_ENV);
    before = app_sensor_get(APP_SENSOR_BEFORE_VALVE);

    p28 = app_param_get_int16(PARAM_ID_P28);
    p31 = app_param_get_int16(PARAM_ID_P31);
    p32 = app_param_get_int16(PARAM_ID_P32);
    p33 = app_param_get_int16(PARAM_ID_P33);

    /* E1：环境 ≤ P33 持续 3min */
    if (app_sensor_is_valid(APP_SENSOR_ENV) && (env <= p33))
    {
        if (s_e1_ms < DF_E12_CONFIRM_MS)
        {
            s_e1_ms += APP_TICK_MS;
        }
    }
    else
    {
        s_e1_ms = 0;
    }

    /* E2：阀前 ≤ P31 持续 3min */
    if (app_sensor_is_valid(APP_SENSOR_BEFORE_VALVE) && (before <= p31))
    {
        if (s_e2_ms < DF_E12_CONFIRM_MS)
        {
            s_e2_ms += APP_TICK_MS;
        }
    }
    else
    {
        s_e2_ms = 0;
    }

    /* E3：累计制热 ≥ P28（单位 0.1min，450 = 45.0min = 2700s = 2700000ms）
     *     且连续制热 ≥ 5min */
    total_need_ms = (uint32_t)p28 * 6000U;
    s_e3_ok = (s_heat_total_ms >= total_need_ms) && (s_heat_cont_ms >= DF_CONT_HEAT_MS);

    /* E4：(环境 − 阀前) ≥ P32 持续 30s */
    if (app_sensor_is_valid(APP_SENSOR_ENV) &&
        app_sensor_is_valid(APP_SENSOR_BEFORE_VALVE) &&
        ((int16_t)(env - before) >= p32))
    {
        if (s_e4_ms < DF_E4_CONFIRM_MS)
        {
            s_e4_ms += APP_TICK_MS;
        }
    }
    else
    {
        s_e4_ms = 0;
    }

    return (s_e1_ms >= DF_E12_CONFIRM_MS) &&
           (s_e2_ms >= DF_E12_CONFIRM_MS) &&
           s_e3_ok &&
           (s_e4_ms >= DF_E4_CONFIRM_MS);
}

void app_defrost_reset_enter(void)
{
    s_e1_ms = 0;
    s_e2_ms = 0;
    s_e4_ms = 0;
    s_e3_ok = false;

    /* 连续制热运行中断：离开制热 RUN 就清零，重新累计；
     * 累计制热运行 s_heat_total_ms 不清——跨启停累计 */
    s_heat_cont_ms = 0;
}

void app_defrost_start(void)
{
    int16_t p35;

    s_phase    = DF_PREPARE;
    s_ms       = 0;
    s_valve_on = false;
    s_fan_on   = false;

    /* t=0：停压缩机 + 风机。这一瞬间就是化霜计时起点，P29 的 8min 包含后面的 60s 准备 */
    app_io_comp_set(false);
    app_io_fan_set(false);

    /* EEV 切到 P35 的化霜开度（P35 单位 0.1P，默认 4800 = 480.0P，除 10 得 P） */
    p35 = app_param_get_int16(PARAM_ID_P35);
    app_io_eev_set_p((float)p35 / 10.0f);

    /* 进入计时清零，化霜结束后重新累计 */
    app_defrost_reset_enter();
}

app_defrost_state_t app_defrost_tick_10ms(void)
{
    int16_t  before;
    int16_t  outlet;
    int16_t  p29;
    int16_t  p30;
    int16_t  p34;
    uint32_t p29_ms;

    s_ms += APP_TICK_MS;

    switch (s_phase)
    {
    case DF_PREPARE:
        /* t=30s：四通阀得电（制冷位），为化霜建立制冷循环 */
        if ((s_ms >= DF_VALVE_ON_MS) && (s_valve_on == false))
        {
            app_io_valve_set(APP_MODE_COOL);
            s_valve_on = true;
        }

        /* t=60s：压缩机启动，进入化霜运行 */
        if (s_ms >= DF_COMP_ON_MS)
        {
            app_io_comp_set(true);
            s_phase = DF_RUN;
            s_ms    = 0;
        }
        break;

    case DF_RUN:
        before = app_sensor_get(APP_SENSOR_BEFORE_VALVE);
        outlet = app_sensor_get(APP_SENSOR_OUTLET);

        p29 = app_param_get_int16(PARAM_ID_P29);
        p30 = app_param_get_int16(PARAM_ID_P30);
        p34 = app_param_get_int16(PARAM_ID_P34);

        /* P29 单位 0.1min，80 = 8.0min = 480s = 480000ms */
        p29_ms = (uint32_t)p29 * 6000U;

        /* 退出条件三选一：阀前到温 / 超时 / 出水防冻 */
        if ((app_sensor_is_valid(APP_SENSOR_BEFORE_VALVE) && (before >= p30)) ||
            (s_ms >= p29_ms) ||
            (app_sensor_is_valid(APP_SENSOR_OUTLET) && (outlet <= p34)))
        {
            app_io_comp_set(false);     /* t=0：停压缩机 */
            s_phase    = DF_EXIT;
            s_ms       = 0;
            s_valve_on = true;          /* 阀还在制冷位，等 55s 再失电 */
        }
        break;

    case DF_EXIT:
        /* t=55s：四通阀失电（制热位） */
        if ((s_ms >= DF_VALVE_OFF_MS) && s_valve_on)
        {
            app_io_valve_set(APP_MODE_HEAT);
            s_valve_on = false;
        }

        /* t=65s：风机启动 */
        if ((s_ms >= DF_FAN_ON_MS) && (s_fan_on == false))
        {
            app_io_fan_set(true);
            s_fan_on = true;
        }

        /* t=70s：压缩机启动，EEV 回 350P，恢复制热 */
        if (s_ms >= DF_COMP_RESTART_MS)
        {
            app_io_comp_set(true);
            app_io_eev_set_p(APP_EEV_STANDBY_P);

            /* 化霜完成：累计/连续制热时间都清零，重新开始下一个化霜周期 */
            s_heat_total_ms = 0;
            s_heat_cont_ms  = 0;

            s_phase = DF_IDLE;
            return APP_DEFROST_DONE;
        }
        break;

    default:
        break;
    }

    return APP_DEFROST_RUNNING;
}

void app_defrost_abort(void)
{
    /* 只复位状态机，不动 IO：统一出口是 app_control_force_off() */
    s_phase    = DF_IDLE;
    s_ms       = 0;
    s_valve_on = false;
    s_fan_on   = false;
}