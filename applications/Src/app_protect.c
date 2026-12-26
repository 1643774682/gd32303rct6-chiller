#include "app_protect.h"
#include "app_config.h"
#include "app_params.h"
#include "app_sensor.h"

#define PROTECT_SENSOR_CONFIRM_MS   (1000U)      /* 传感器无效确认时间 */
#define PROTECT_STARTUP_MUTE_MS     (5000U)      /* 上电屏蔽 ADC 窗口未满前不判故障 */
#define PROTECT_FLOW_GATE_MS        (90000U)     /* 上电水流安全闸门 90s 考核窗口 */
#define PROTECT_FLOW_WINDOW_MS      (90000U)     /* 运行期判断窗口 */
#define PROTECT_FLOW_JUDGE_MS       (10000U)     /* 窗口内需连续达标 10s */

static bool        s_fault;              /* 1=已锁存故障 */
static app_fault_t s_first_fault;        /* 第一个故障 */
static uint16_t    s_sensor_bits;        /* C09 */
static uint16_t    s_system_bits;        /* C10（只保存需要上报的位） */
static uint32_t    s_startup_ms;         /* 上电后用于 5s 屏蔽和 90s 水流闸门 */
static bool        s_flow_gate_done;     /* 1=上电 90s 水流闸门已判定 */
static uint32_t    s_flow_ok_ms;         /* 窗口内"连续达标"累计时间,一断就清零 */
static uint32_t    s_flow_window_ms;     /* 运行期考核窗口计时 */
static bool        s_flow_window_ok;     /* 1=本窗口已证明过连续 10s 达标 */

static uint16_t    s_sensor_cnt[APP_SENSOR_MAX];    /* 每路无效持续时间,10ms 单位 */

/* 传感器故障连续无效满 1s 才置位 */
static void app_protect_sensor(app_sensor_ch_t ch, uint16_t bit, app_fault_t fault)
{
    if (app_sensor_is_valid(ch))
    {
        s_sensor_cnt[ch] = 0;
        return;
    }

    if (s_sensor_cnt[ch] < 0xFFFFU)
    {
        s_sensor_cnt[ch]++;
    }

    if (s_sensor_cnt[ch] < (PROTECT_SENSOR_CONFIRM_MS / 10U))
    {
        return;
    }

    s_sensor_bits |= bit;

    if (s_fault == false)
    {
        s_fault       = true;
        s_first_fault = fault;
    }
}

/* 只锁存故障，不置位 C10 上报位（用于保留逻辑但协议要求上报 0 的进水保护） */
static void app_protect_latch(app_fault_t fault)
{
    if (s_fault == false)
    {
        s_fault       = true;
        s_first_fault = fault;
    }
}

/* 系统故障确认（记录 C10 位并锁存第一个故障） */
static void app_protect_system(uint16_t bit, app_fault_t fault)
{
    s_system_bits |= bit;
    app_protect_latch(fault);
}

void app_protect_init(void)
{
    uint16_t i;

    s_fault       = false;
    s_first_fault = APP_FAULT_NONE;
    s_sensor_bits = 0;
    s_system_bits = 0;
    s_startup_ms  = 0;
    s_flow_gate_done = false;
    s_flow_ok_ms  = 0;
    s_flow_window_ms = 0;
    s_flow_window_ok = false;

    for (i = 0; i < (uint16_t)APP_SENSOR_MAX; i++)
    {
        s_sensor_cnt[i] = 0;
    }
}

void app_protect_tick_10ms(app_mode_t mode)
{
    int16_t  inlet;
    int16_t  exhaust;
    int16_t  env;
    int16_t  p02;
    int16_t  p03;
    int16_t  p04;
    int16_t  p05;
    int16_t  p06;
    int16_t  p07;
    uint16_t flow;

    (void)mode;

    /* 5s 屏蔽和 90s 水流闸门 */
    if (s_startup_ms < 0xFFFFFFFFU)
    {
        s_startup_ms += APP_TICK_MS;
    }

    /* 上电屏蔽 5s */
    if (s_startup_ms < PROTECT_STARTUP_MUTE_MS)
    {
        return;
    }

    /* 传感器故障先查：C09 bit0~bit6 顺序固定，T6 预留通道不判断。
     * 检测逻辑与进水一致：开/短路无效连续 1s 确认后锁存；多路同时无效可同时置位。 */
    app_protect_sensor(APP_SENSOR_ENV,          0x0001U, APP_FAULT_SENSOR_ENV);
    app_protect_sensor(APP_SENSOR_OUTLET,       0x0002U, APP_FAULT_SENSOR_OUTLET);
    app_protect_sensor(APP_SENSOR_INLET,        0x0004U, APP_FAULT_SENSOR_INLET);
    app_protect_sensor(APP_SENSOR_AFTER_VALVE,  0x0008U, APP_FAULT_SENSOR_AFTER_VALVE);
    app_protect_sensor(APP_SENSOR_EXHAUST,      0x0010U, APP_FAULT_SENSOR_EXHAUST);
    app_protect_sensor(APP_SENSOR_BEFORE_VALVE, 0x0020U, APP_FAULT_SENSOR_BEFORE_VALVE);
    app_protect_sensor(APP_SENSOR_RETURN,       0x0040U, APP_FAULT_SENSOR_RETURN);

    if (s_fault)
    {
        return;         /* 已锁存,不再叠加 */
    }

    inlet   = app_sensor_get(APP_SENSOR_INLET);
    exhaust = app_sensor_get(APP_SENSOR_EXHAUST);
    env     = app_sensor_get(APP_SENSOR_ENV);

#if (APP_FLOW_FAKE_REPORT_ENABLE != 0)
    /* 水流量硬件电路修改期间，故障判断也使用假值，避免误报水流故障导致停机 */
    flow = APP_FLOW_FAKE_PROTECT_0P1LPM;
#elif (APP_FLOW_PROTECT_ENABLE != 0)
    flow = app_sensor_flow_0p1lpm();
#else
    /* 与裸机 app_protect.c 保持一致：硬件水流量电路设计问题期间强制绕过。
     * 置 APP_FLOW_PROTECT_ENABLE=1 即可切到真实流量。 */
    flow = 0xFFFFU;
#endif

    p02 = app_param_get_int16(PARAM_ID_P02);
    p03 = app_param_get_int16(PARAM_ID_P03);
    p04 = app_param_get_int16(PARAM_ID_P04);
    p05 = app_param_get_int16(PARAM_ID_P05);
    p06 = app_param_get_int16(PARAM_ID_P06);
    p07 = app_param_get_int16(PARAM_ID_P07);

    /* C10 bit0 排气过高 */
    if (app_sensor_is_valid(APP_SENSOR_EXHAUST) && (exhaust > p07))
    {
        app_protect_system(0x0001U, APP_FAULT_EXHAUST_HIGH);
        return;
    }

    /* C10 bit9 环境温度过高/过低保护（协议合并为一位） */
    if (app_sensor_is_valid(APP_SENSOR_ENV) && (env > p03))
    {
        app_protect_system(0x0200U, APP_FAULT_ENV_HIGH);
        return;
    }

    /* C10 bit9 环境温度过低（与过高共用 bit9） */
    if (app_sensor_is_valid(APP_SENSOR_ENV) && (env < p04))
    {
        app_protect_system(0x0200U, APP_FAULT_ENV_LOW);
        return;
    }

    /* C10 bit3 水流故障 */
    if (s_flow_gate_done == false)
    {
        if (flow >= (uint16_t)p02)
        {
            if (s_flow_ok_ms < 0xFFFFFFFFU)
            {
                s_flow_ok_ms += APP_TICK_MS;
            }
        }
        else
        {
            s_flow_ok_ms = 0;
        }

        if (s_startup_ms >= PROTECT_FLOW_GATE_MS)
        {
            s_flow_gate_done = true;

            if (s_flow_ok_ms < PROTECT_FLOW_JUDGE_MS)
            {
                app_protect_system(0x0008U, APP_FAULT_FLOW);
                return;
            }

            s_flow_ok_ms     = 0;
            s_flow_window_ms = 0;
            s_flow_window_ok = false;
        }
    }
    else
    {
        if (flow >= (uint16_t)p02)
        {
            if (s_flow_ok_ms < 0xFFFFFFFFU)
            {
                s_flow_ok_ms += APP_TICK_MS;
            }
        }
        else
        {
            s_flow_ok_ms = 0;
        }

        if (s_flow_ok_ms >= PROTECT_FLOW_JUDGE_MS)
        {
            s_flow_window_ok = true;
        }

        if (s_flow_window_ms < 0xFFFFFFFFU)
        {
            s_flow_window_ms += APP_TICK_MS;
        }

        if (s_flow_window_ms >= PROTECT_FLOW_WINDOW_MS)
        {
            s_flow_window_ms = 0;

            if (s_flow_window_ok == false)
            {
                app_protect_system(0x0008U, APP_FAULT_FLOW);
                return;
            }

            s_flow_window_ok = false;
            s_flow_ok_ms     = 0;
        }
    }

    /* 进水温度过高保护：保留 P05/P06 原有判断和停机锁存逻辑，
     * 但按确认口径 C10 bit4/bit5 固定上报 0，因此只锁存故障、不置 s_system_bits。 */
    if (app_sensor_is_valid(APP_SENSOR_INLET) && (inlet >= p05))
    {
        app_protect_latch(APP_FAULT_WATER_HIGH);
        return;
    }

    /* 进水温度过低保护：同上，只锁存不置 C10 bit4/bit5 */
    if (app_sensor_is_valid(APP_SENSOR_INLET) && (inlet < p06))
    {
        app_protect_latch(APP_FAULT_WATER_LOW);
        return;
    }
}

bool app_protect_is_fault(void)
{
    return s_fault;
}

bool app_protect_flow_gate_passed(void)
{
    return (s_flow_gate_done == true) && ((s_system_bits & 0x0008U) == 0U);
}

uint16_t app_protect_sensor_bits(void)
{
    return s_sensor_bits;
}

uint16_t app_protect_system_bits(void)
{
    return s_system_bits;
}

app_fault_t app_protect_first_fault(void)
{
    return s_first_fault;
}