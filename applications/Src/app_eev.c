#include "app_eev.h"
#include "app_config.h"
#include "app_params.h"
#include "app_sensor.h"
#include "app_io.h"

#define EEV_HOLD_MS             (30000U)        /* 压缩机合闸后保压 30s */
#define EEV_START_HOLD_MS       (180000U)       /* 初开度保持 3min */
#define EEV_EXHAUST_CHECK_MS    (1000U)         /* 排气干预状态 1s 检查一次 */
#define EEV_MANUAL_PERIOD_MS    (1000U)         /* 手动模式 1s 下发一次 */

/* 物理量常量,单位 P(不是 0.1P) */
#define EEV_STANDBY_P           (350.0f)        /* 待机/保压开度 350P */
#define EEV_OPEN_MIN_P          (120.0f)        /* 初开度下限 120P */
#define EEV_OPEN_MAX_P          (480.0f)        /* 初开度上限/闭环上限/排气干预 480P */

typedef enum
{
    EEV_ST_IDLE = 0,
    EEV_ST_HOLD,            /* 首次启动/换向/关机重启:30s 后走初开度 */
    EEV_ST_RESUME,          /* 到温停机后同模式重启:30s 后直接回闭环 */
    EEV_ST_START,           /* 初开度保持 3min */
    EEV_ST_CLOSED,
    EEV_ST_EXHAUST,
    EEV_ST_MANUAL
} eev_state_t;

/* 当前全局状态 */
static eev_state_t s_state;
static uint32_t    s_ms;            /* 当前状态内的计时,单位 ms */
static uint32_t    s_exhaust_ms;    /* 闭环内排气检查计时,独立于 P17 周期 */
static bool        s_closed_first;  /* 刚进闭环:第一拍立即调节,不等 P17 */
static float       s_current_p;     /* 当前开度,单位 P */
static float       s_last_dtc_c;    /* 上一次过热度,单位 ℃ */
static bool        s_had_closed;    /* 本次运行是否进过闭环 */
static bool        s_comp_was_on;   /* 上一拍压缩机状态,用于抓下降沿 */
static app_mode_t  s_stop_mode;     /* 压缩机停止瞬间的模式 */

/* P14/P13 得 P，P15/P16 得系数，P18~P27 得 ℃ */
static float eev_param_0p1(param_id_t id)
{
    return (float)app_param_get_int16(id) / 10.0f;
}

/* 传感器温度 */
static float eev_sensor_c(app_sensor_ch_t ch)
{
    return (float)app_sensor_get(ch) / 10.0f;
}

/* 开度夹范围 */
static float eev_clamp(float v, float lo, float hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

/* 开度下发 */
static void eev_apply(void)
{
    app_io_eev_set_p(s_current_p);
}

/* DTS 查表开度 */
static float eev_target_superheat(app_mode_t mode, float ref_c)
{
    if (mode == APP_MODE_HEAT)
    {
        if (ref_c <= 20.0f)
        {
            return eev_param_0p1(PARAM_ID_P18);
        }
        if (ref_c <= 30.0f)
        {
            return eev_param_0p1(PARAM_ID_P19);
        }
        if (ref_c <= 40.0f)
        {
            return eev_param_0p1(PARAM_ID_P20);
        }
        return eev_param_0p1(PARAM_ID_P21);
    }

    if (ref_c <= 5.0f)
    {
        return eev_param_0p1(PARAM_ID_P22);
    }
    if (ref_c <= 10.0f)
    {
        return eev_param_0p1(PARAM_ID_P23);
    }
    if (ref_c <= 20.0f)
    {
        return eev_param_0p1(PARAM_ID_P24);
    }
    return eev_param_0p1(PARAM_ID_P25);
}

/* 初开度设置:制热 = 环境℃ * 5.5 + 160P,制冷 = 出水℃ * 10.0 + 120P */
static float eev_calc_initial(app_mode_t mode)
{
    float t;

    if (mode == APP_MODE_HEAT)
    {
        if (app_sensor_is_valid(APP_SENSOR_ENV) == false)
        {
            return s_current_p;
        }
        t = eev_sensor_c(APP_SENSOR_ENV);
        return eev_clamp(t * 5.5f + 160.0f, EEV_OPEN_MIN_P, EEV_OPEN_MAX_P);
    }

    if (mode == APP_MODE_COOL)
    {
        if (app_sensor_is_valid(APP_SENSOR_OUTLET) == false)
        {
            return s_current_p;
        }
        t = eev_sensor_c(APP_SENSOR_OUTLET);
        return eev_clamp(t * 10.0f + 120.0f, EEV_OPEN_MIN_P, EEV_OPEN_MAX_P);
    }

    return s_current_p;
}

/* 闭环调节
 * DTC  = 回气 - 阀前(制热) / 回气 - 阀后(制冷)，单位 ℃
 * DTS  = P18~P25 分段，单位 ℃
 * KP   = P15/10，KD = P16/10，无量纲
 * 开度 = KP*(DTC-DTS) + KD*(DTC-DTCn-1)，单位 P */
static void eev_closed_step(app_mode_t mode)
{
    float ret_c;
    float ref_c;
    float dtc;
    float dts;
    float kp;
    float kd;
    float delta;

    if (app_sensor_is_valid(APP_SENSOR_RETURN) == false)
    {
        return;
    }
    ret_c = eev_sensor_c(APP_SENSOR_RETURN);

    if (mode == APP_MODE_HEAT)
    {
        if (app_sensor_is_valid(APP_SENSOR_BEFORE_VALVE) == false)
        {
            return;
        }
        ref_c = eev_sensor_c(APP_SENSOR_BEFORE_VALVE);
    }
    else if (mode == APP_MODE_COOL)
    {
        if (app_sensor_is_valid(APP_SENSOR_AFTER_VALVE) == false)
        {
            return;
        }
        ref_c = eev_sensor_c(APP_SENSOR_AFTER_VALVE);
    }
    else
    {
        return;
    }

    dtc = ret_c - ref_c;
    dts = eev_target_superheat(mode, ref_c);

    kp = eev_param_0p1(PARAM_ID_P15);       /* 50 -> 5.0 */
    kd = eev_param_0p1(PARAM_ID_P16);       /* 20 -> 2.0 */

    /* 首次进入闭环时,按约定用 0 起算 */
    delta = kp * (dtc - dts) + kd * (dtc - s_last_dtc_c);

    s_last_dtc_c = dtc;

    /* 输出夹到 P14(最小开度,默认 80P) */
    s_current_p = eev_clamp(s_current_p + delta,
                            eev_param_0p1(PARAM_ID_P14),
                            EEV_OPEN_MAX_P);

    eev_apply();
}

void app_eev_init(void)
{
    s_state        = EEV_ST_IDLE;
    s_ms           = 0;
    s_exhaust_ms   = 0;
    s_closed_first = false;
    s_current_p    = EEV_STANDBY_P;
    s_last_dtc_c   = 0.0f;
    s_had_closed   = false;
    s_comp_was_on  = false;
    s_stop_mode    = APP_MODE_NONE;
}

void app_eev_tick_10ms(app_mode_t mode, bool comp_on, bool defrost)
{
    /* 化霜:EEV 由 app_defrost 全权控制(P35/350P),本模块只复位状态 */
    if (defrost)
    {
        s_state = EEV_ST_IDLE;
        s_ms    = 0;
        return;
    }

    /* 手动模式:P12=0 时按 P13 走,P12 是 0/1 枚举,不换算 */
    if (app_param_get_int16(PARAM_ID_P12) == 0)
    {
        if (s_state != EEV_ST_MANUAL)
        {
            s_state = EEV_ST_MANUAL;
            s_ms    = 0;
        }

        s_ms += APP_TICK_MS;
        if (s_ms >= EEV_MANUAL_PERIOD_MS)
        {
            s_ms = 0;

            /* P13 单位 0.1P(/10),范围 0~480P */
            s_current_p = eev_clamp(eev_param_0p1(PARAM_ID_P13), 0.0f, EEV_OPEN_MAX_P);
            eev_apply();
        }
        return;
    }

    /* 压缩机停:记录停机瞬间的模式,回 IDLE,350P */
    if (comp_on == false)
    {
        if (s_comp_was_on)
        {
            s_stop_mode   = mode;       /* 到温停机时 mode 仍是 COOL/HEAT；
                                           关机时是 NONE，用来区分两条重启路径 */
            s_comp_was_on = false;
        }

        /* 已经回到无模式(关机/换向完成/上电待机) */
        if (mode == APP_MODE_NONE)
        {
            s_had_closed = false;
        }

        if (s_state != EEV_ST_IDLE)
        {
            s_state     = EEV_ST_IDLE;
            s_ms        = 0;
            s_current_p = EEV_STANDBY_P;
            eev_apply();
        }
        else
        {
            /* 停机后 350P 可能被驱动丢弃 */
            s_ms += APP_TICK_MS;
            if (s_ms >= EEV_MANUAL_PERIOD_MS)
            {
                s_ms        = 0;
                s_current_p = EEV_STANDBY_P;
                eev_apply();
            }
        }
        return;
    }

    /* 压缩机在转,但这一拍是刚合闸:抓上升沿 */
    s_comp_was_on = true;

    switch (s_state)
    {
    case EEV_ST_IDLE:
        /* 压缩机刚合闸，分两条路：
         *   到温停机后同模式重启 → RESUME，只保压 30s 就回闭环；
         *   首次启动 / 换向 / 关机重启 → HOLD，30s → 初开度 → 3min → 闭环 */
        s_ms        = 0;
        s_current_p = EEV_STANDBY_P;
        eev_apply();

        if (s_had_closed &&
            (mode != APP_MODE_NONE) &&
            (mode == s_stop_mode))
        {
            s_state = EEV_ST_RESUME;
        }
        else
        {
            s_state = EEV_ST_HOLD;
        }
        break;

    case EEV_ST_RESUME:
        /* 到温停机后重启:350P 保持 30s,然后直接回闭环,保留上次的开度 */
        s_ms += APP_TICK_MS;
        if (s_ms >= EEV_HOLD_MS)
        {
            s_ms           = 0;
            s_exhaust_ms   = EEV_EXHAUST_CHECK_MS;  /* 进闭环第一拍先查一次排气 */
            s_closed_first = true;
            s_state        = EEV_ST_CLOSED;
        }
        break;

    case EEV_ST_HOLD:
        s_ms += APP_TICK_MS;
        if (s_ms >= EEV_HOLD_MS)
        {
            s_current_p  = eev_calc_initial(mode);
            s_last_dtc_c = 0.0f;
            s_ms         = 0;
            s_state      = EEV_ST_START;
            eev_apply();
        }
        break;

    case EEV_ST_START:
        s_ms += APP_TICK_MS;
        if (s_ms >= EEV_START_HOLD_MS)
        {
            s_ms           = 0;
            s_exhaust_ms   = EEV_EXHAUST_CHECK_MS;  /* 进闭环第一拍先查一次排气 */
            s_closed_first = true;
            s_last_dtc_c   = 0.0f;
            s_had_closed   = true;
            s_state        = EEV_ST_CLOSED;
        }
        break;

    case EEV_ST_CLOSED:
    {
        float    exhaust_c;
        float    p26_c;
        uint32_t period_ms;

        s_ms         += APP_TICK_MS;
        s_exhaust_ms += APP_TICK_MS;

        /* 排气干预:独立 1s 节拍,不受 P17 周期约束 */
        if (s_exhaust_ms >= EEV_EXHAUST_CHECK_MS)
        {
            s_exhaust_ms = 0;

            exhaust_c = eev_sensor_c(APP_SENSOR_EXHAUST);
            p26_c     = eev_param_0p1(PARAM_ID_P26);    /* 950 -> 95.0℃ */

            if (app_sensor_is_valid(APP_SENSOR_EXHAUST) && (exhaust_c >= p26_c))
            {
                s_current_p = EEV_OPEN_MAX_P;
                eev_apply();
                s_state = EEV_ST_EXHAUST;
                s_ms    = 0;
                break;
            }
        }

        /* 刚进闭环:立即调一拍,之后才按 P17 周期走 */
        if (s_closed_first)
        {
            s_closed_first = false;
            s_ms           = 0;
            eev_closed_step(mode);
            break;
        }

        /* P17 单位 0.1s:450 -> 45.0s -> 45000ms */
        period_ms = (uint32_t)(eev_param_0p1(PARAM_ID_P17) * 1000.0f);

        if (s_ms < period_ms)
        {
            break;
        }
        s_ms = 0;

        eev_closed_step(mode);
        break;
    }

    case EEV_ST_EXHAUST:
    {
        float exhaust_c;
        float p26_c;
        float p27_c;
        float recover_c;

        s_ms += APP_TICK_MS;
        if (s_ms < EEV_EXHAUST_CHECK_MS)
        {
            break;
        }
        s_ms = 0;

        exhaust_c = eev_sensor_c(APP_SENSOR_EXHAUST);
        p26_c     = eev_param_0p1(PARAM_ID_P26);
        p27_c     = eev_param_0p1(PARAM_ID_P27);        /* 30 -> 3.0℃ */
        recover_c = p26_c - 3.0f * p27_c;               /* 95.0 - 9.0 = 86.0℃ */

        if (app_sensor_is_valid(APP_SENSOR_EXHAUST) && (exhaust_c < recover_c))
        {
            s_last_dtc_c   = 0.0f;
            s_ms           = 0;
            s_exhaust_ms   = EEV_EXHAUST_CHECK_MS;      /* 进闭环第一拍先查一次排气 */
            s_closed_first = true;
            s_state        = EEV_ST_CLOSED;
        }
        break;
    }

    case EEV_ST_MANUAL:
    default:
        s_state = EEV_ST_IDLE;
        s_ms    = 0;
        break;
    }
}