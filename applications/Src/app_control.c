#include "app_control.h"
#include "app_config.h"
#include "app_io.h"
#include "app_sensor.h"
#include "app_params.h"
#include "app_defrost.h"
#include "app_protect.h"

/* 内部状态 */
static app_mode_t  s_mode;              /* 已提交模式,只在阀动作时更新 */
static app_mode_t  s_target;            /* 用户意图,只在 S1/S0 能改 */
static app_phase_t s_phase;             /* 当前阶段 */
static uint32_t    s_phase_ms;          /* 当前阶段计时:ms */

static uint32_t    s_run_ms;            /* 压缩机连续运行时间 */
static uint32_t    s_comp_off_ms;       /* 压缩机连续停机时间 */
static uint32_t    s_idle_ms;           /* 待机 5min 计时,只在 IDLE && target==mode 时累加 */

static int16_t     s_tset;              /* 设定温度,0.1℃ */

static bool        s_power_off_req;     /* S0=0 停止请求 */
static bool        s_power_on_req;      /* S0=1 启动请求 */
static bool        s_gate_power_req;    /* 上电 90s 水流闸门期间记录的 S0 */
static bool        s_gate_passed;       /* 上一次看到的闸门状态 */
static bool        s_sw_from_idle;      /* 本次换向是否由待机/停机发起 */

/* 内部函数声明 */
static void app_phase_enter(app_phase_t ph);
static bool app_run_condition(app_mode_t m);
static bool app_stop_condition(app_mode_t m);
static void app_stop_comp_fan(void);
static void app_stop_to_standby(void);

/* 进入指定阶段，统一清零阶段计时 */
static void app_phase_enter(app_phase_t ph)
{
    s_phase = ph;
    s_phase_ms = 0;

    switch (ph)
    {
    case APP_PH_IDLE:
        /* 进入温度待机后,5min 计时从 0 开始 */
        s_idle_ms = 0;
        break;

    case APP_PH_START_FAN:
        /* 阶段一进来就开风机,5s 后启动压缩机 */
        app_io_fan_set(true);
        break;

    case APP_PH_STANDBY:
        s_run_ms = 0;
        s_idle_ms = 0;
        break;

    default:
        break;
    }
}

/* 启动条件 -> 制冷要求水温高于设定，制热要求水温低于设定 */
static bool app_run_condition(app_mode_t m)
{
    int16_t tw = app_sensor_water_in();

    if (m == APP_MODE_COOL)
    {
        return (tw > s_tset);
    }
    if (m == APP_MODE_HEAT)
    {
        return (tw < s_tset);
    }
    return false;
}

/* 停机条件 -> 制冷水温 <= 设定，制热水温 >= 设定 */
static bool app_stop_condition(app_mode_t m)
{
    int16_t tw = app_sensor_water_in();

    if (m == APP_MODE_COOL)
    {
        return (tw <= s_tset);
    }
    if (m == APP_MODE_HEAT)
    {
        return (tw >= s_tset);
    }
    return false;
}

/* 停压缩机 + 停风机 + EEV 350P（所有停机统一走这里,保证 EEV 不会漏） */
static void app_stop_comp_fan(void)
{
    app_io_comp_set(false);
    app_io_fan_set(false);
    app_io_eev_set_p(APP_EEV_STANDBY_P);
}

/* 正常停止(非运行阶段收到 S0=0): 停压缩机/风机, EEV 350P, 四通阀失电, 回待机 */
static void app_stop_to_standby(void)
{
    app_stop_comp_fan();
    app_io_valve_set(APP_MODE_HEAT);

    s_mode = APP_MODE_NONE;
    s_run_ms = 0;
    s_idle_ms = 0;
    s_power_off_req = false;
    s_power_on_req = false;

    app_phase_enter(APP_PH_STANDBY);
}

void app_control_init(void)
{
    s_mode = APP_MODE_NONE;
    s_target = APP_MODE_NONE;
    s_phase = APP_PH_STANDBY;
    s_phase_ms = 0;
    s_run_ms = 0;
    s_comp_off_ms = 0;
    s_idle_ms = 0;

    /* S1 设定温度不做掉电保存，上电回默认 5.0℃（协议默认 50），由主机在启动前重新下发 S1 */
    s_tset = APP_TSET_DEFAULT;
    s_power_off_req = false;
    s_power_on_req = false;
    s_sw_from_idle = false;
    s_gate_power_req = false;
    s_gate_passed = false;

    app_defrost_init();
}

/* 主机命令(启动/停止),化霜期间完全屏蔽停止指令 */
void app_control_on_power(bool on)
{
    /* 上电 90s 水流安全闸门期间只记录最新指令，不执行 */
    if (app_protect_flow_gate_passed() == false)
    {
        s_gate_power_req = on;
        return;
    }

    if (on)
    {
        /* 只有在"停着"的状态才接受启动请求 */
        if (s_phase == APP_PH_STANDBY || s_phase == APP_PH_STOP_BALANCE)
        {
            s_power_on_req = true;
        }
        s_power_off_req = false;
    }
    else
    {
        /* 化霜期间必须完全屏蔽停止指令 */
        if (s_phase == APP_PH_DEFROST)
        {
            return;
        }

        /* 机组已经处于停止状态 */
        if (s_phase == APP_PH_STANDBY || s_phase == APP_PH_STOP_BALANCE)
        {
            return;
        }
        s_power_off_req = true;
        s_power_on_req  = false;
    }
}

/* 设定温度写入 */
void app_control_on_setpoint(int16_t tset)
{
    int16_t tw;
    int16_t lo;
    int16_t hi;

    /* 先按协议 S1 范围 2.8~40.0℃ 夹一次，再按参数表 P09 下限/P08 上限夹 */
    if (tset < APP_TSET_PROTO_MIN)
    {
        tset = APP_TSET_PROTO_MIN;
    }
    if (tset > APP_TSET_PROTO_MAX)
    {
        tset = APP_TSET_PROTO_MAX;
    }

    lo = app_param_get_int16(PARAM_ID_P09);
    hi = app_param_get_int16(PARAM_ID_P08);

    if (tset < lo)
    {
        tset = lo;
    }
    if (tset > hi)
    {
        tset = hi;
    }

    s_tset = tset;
    tw = app_sensor_water_in();

    if (tset > tw)
    {
        s_target = APP_MODE_HEAT;
    }
    else if (tset < tw)
    {
        s_target = APP_MODE_COOL;
    }
    else
    {
        /* 相等模式不变 */
        if ((s_phase != APP_PH_STANDBY) && (s_mode != APP_MODE_NONE))
        {
            s_target = s_mode;
        }
    }
}

/* 故障/断电全停,回待机 */
void app_control_force_off(void)
{
    if (s_phase == APP_PH_DEFROST)
    {
        app_defrost_abort();
    }

    app_io_comp_set(false);
    app_io_fan_set(false);
    app_io_valve_set(APP_MODE_HEAT);
    app_io_eev_stop();
    app_io_pump_stop();

    s_mode = APP_MODE_NONE;
    s_run_ms = 0;
    s_idle_ms = 0;
    s_power_off_req = false;
    s_power_on_req = false;
    s_gate_power_req = false;

    app_phase_enter(APP_PH_STANDBY);
}

void app_control_tick_10ms(void)
{
    s_phase_ms += APP_TICK_MS;

    if (app_io_comp_is_on())
    {
        s_comp_off_ms = 0;
        if (s_phase == APP_PH_RUN)
        {
            s_run_ms += APP_TICK_MS;
        }
    }
    else
    {
        s_run_ms = 0;
        s_comp_off_ms += APP_TICK_MS;
    }

    /* 机组故障为最高优先级 */
    if (app_protect_is_fault())
    {
        app_control_force_off();
        return;
    }

    /* 上电 90s 水流闸门：刚通过那一拍,按闸门期间记录的最新 S0 决定是否启动 */
    if (s_gate_passed == false)
    {
        if (app_protect_flow_gate_passed() != false)
        {
            s_gate_passed = true;

            if (s_gate_power_req)
            {
                s_power_on_req = true;
            }
            s_gate_power_req = false;
        }
    }

    /* 化霜独占 */
    if (s_phase == APP_PH_DEFROST)
    {
        if (app_defrost_tick_10ms() == APP_DEFROST_DONE)
        {
            s_mode = APP_MODE_HEAT;
            s_run_ms = 0;           /* 化霜后压缩机重新计时 */
            app_phase_enter(APP_PH_RUN);
        }
        return;
    }

    if ((s_phase != APP_PH_RUN) || (s_mode != APP_MODE_HEAT))
    {
        app_defrost_reset_enter();
    }

    /* 水泵回待机状态 */
    if (s_power_off_req && s_phase != APP_PH_RUN)
    {
        s_power_off_req = false;
        app_stop_to_standby();
        return;
    }

    /* 阶段运行 */
    switch (s_phase)
    {
    case APP_PH_STANDBY:
        if (s_power_on_req)
        {
            int16_t tw = app_sensor_water_in();
            s_power_on_req = false;

            if (s_tset > tw)
            {
                s_target = APP_MODE_HEAT;
            }
            else if (s_tset < tw)
            {
                s_target = APP_MODE_COOL;
            }
            else
            {
                s_target = APP_MODE_NONE;
            }

            if (s_target != APP_MODE_NONE)
            {
                app_io_valve_set(s_target);     /* 阀定位 */
                s_mode = s_target;
                app_phase_enter(APP_PH_VALVE_SETTLE);
            }
        }
        break;

    case APP_PH_STOP_BALANCE:
        if (s_comp_off_ms >= APP_STOP_BALANCE_MS)
        {
            /* 停止流程完成：四通阀强制失电，回待机 */
            app_io_valve_set(APP_MODE_HEAT);
            s_mode = APP_MODE_NONE;
            app_phase_enter(APP_PH_STANDBY);
        }
        break;

    case APP_PH_STOP_HOLD:
        if (s_phase_ms >= APP_STOP_MIN_MS)
        {
            if (s_target != s_mode)
            {
                app_io_eev_set_p(APP_EEV_STANDBY_P);
                s_sw_from_idle = true;
                app_phase_enter(APP_PH_SW_BALANCE);
            }
            else
            {
                app_phase_enter(APP_PH_IDLE);
            }
        }
        break;

    case APP_PH_IDLE:
        if (s_target != s_mode)
        {
            s_idle_ms = 0;
            app_io_eev_set_p(APP_EEV_STANDBY_P);
            s_sw_from_idle = true;
            app_phase_enter(APP_PH_SW_BALANCE);
            break;
        }

        s_idle_ms += APP_TICK_MS;
        if (s_idle_ms >= APP_IDLE_RECHECK_MS)
        {
            int16_t tw;
            int16_t h;

            s_idle_ms = 0;
            tw = app_sensor_water_in();
            h  = app_param_get_int16(PARAM_ID_P01);

            if (s_mode == APP_MODE_COOL && tw > s_tset + h)
            {
                app_phase_enter(APP_PH_START_FAN);
            }
            else if (s_mode == APP_MODE_HEAT && tw < s_tset - h)
            {
                app_phase_enter(APP_PH_START_FAN);
            }
        }
        break;

    case APP_PH_SW_BALANCE:
        if (s_phase_ms >= APP_BALANCE_MS)
        {
            app_mode_t vnow = app_io_valve_readback();

            s_mode = vnow;          /* 软件记录跟硬件对齐 */

            if (s_target == vnow)
            {
                /* 取消：阀不动 */
                if (s_sw_from_idle)
                {
                    app_phase_enter(APP_PH_IDLE);
                }
                else if (app_run_condition(s_mode))
                {
                    app_phase_enter(APP_PH_START_FAN);
                }
                else
                {
                    app_phase_enter(APP_PH_IDLE);
                }
            }
            else
            {
                s_mode = s_target;  /* 模式更新点：阀动作瞬间 */
                app_io_valve_set(s_mode);
                app_phase_enter(APP_PH_VALVE_SETTLE);
            }
        }
        break;

    case APP_PH_VALVE_SETTLE:
        if (s_phase_ms >= APP_VALVE_SETTLE_MS)
        {
            if (app_run_condition(s_mode))
            {
                app_phase_enter(APP_PH_START_FAN);
            }
            else
            {
                app_phase_enter(APP_PH_IDLE);
            }
        }
        break;

    case APP_PH_START_FAN:
        if (s_phase_ms >= APP_FAN_PRE_MS)
        {
            app_io_comp_set(true);
            s_run_ms = 0;           /* 最小运行从合闸瞬间计 */
            app_phase_enter(APP_PH_RUN);
        }
        break;

    case APP_PH_RUN:
        if (s_power_off_req)
        {
            if (s_run_ms >= APP_RUN_MIN_MS)
            {
                s_power_off_req = false;
                app_stop_comp_fan();
                app_phase_enter(APP_PH_STOP_BALANCE);
            }
            break;
        }

        /* 换向请求 */
        if (s_target != s_mode)
        {
            if (s_run_ms >= APP_RUN_MIN_MS)
            {
                app_stop_comp_fan();
                s_sw_from_idle = false;
                app_phase_enter(APP_PH_SW_BALANCE);
            }
            break;
        }

        /* 到温停机 */
        if (app_stop_condition(s_mode))
        {
            if (s_run_ms >= APP_RUN_MIN_MS)
            {
                app_stop_comp_fan();
                app_phase_enter(APP_PH_STOP_HOLD);
            }
            break;
        }

        /* 制热中判断是否需要化霜 */
        if (s_mode == APP_MODE_HEAT && app_defrost_check_enter())
        {
            app_defrost_start();
            app_phase_enter(APP_PH_DEFROST);
        }
        break;

    default:
        app_phase_enter(APP_PH_STANDBY);
        break;
    }
}

/* C04 状态：0 待机 / 1 制冷 / 2 制热 / 3 制冷待机 / 4 制热待机 */
uint8_t app_control_status_c04(void)
{
    if (s_phase == APP_PH_STANDBY)
    {
        return 0;
    }

    if (s_phase == APP_PH_DEFROST)
    {
        return 2;
    }

    if (s_mode == APP_MODE_COOL)
    {
        return app_io_comp_is_on() ? 1 : 3;
    }
    if (s_mode == APP_MODE_HEAT)
    {
        return app_io_comp_is_on() ? 2 : 4;
    }

    return 0;
}

app_mode_t app_control_mode(void)
{
    return s_mode;
}

app_phase_t app_control_phase(void)
{
    return s_phase;
}

bool app_control_is_running(void)
{
    return (s_phase == APP_PH_RUN);
}

int16_t app_control_get_setpoint(void)
{
    return s_tset;
}