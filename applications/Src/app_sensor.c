#include "app_sensor.h"
#include "app_config.h"
#include "app_params.h"

#include <rtdevice.h>

#include "drv_adc.h"
#include "drv_flow.h"

/* 编译期检查：应用层通道顺序必须与 drv_adc.h 完全一致 */
typedef char app_sensor_count_check[(APP_SENSOR_MAX == DRV_ADC_CH_MAX) ? 1 : -1];
typedef char app_sensor_exhaust_check[(APP_SENSOR_EXHAUST == DRV_ADC_CH_EXHAUST) ? 1 : -1];
typedef char app_sensor_return_check[(APP_SENSOR_RETURN == DRV_ADC_CH_RETURN) ? 1 : -1];
typedef char app_sensor_before_check[(APP_SENSOR_BEFORE_VALVE == DRV_ADC_CH_BEFORE_VALVE) ? 1 : -1];
typedef char app_sensor_after_check[(APP_SENSOR_AFTER_VALVE == DRV_ADC_CH_AFTER_VALVE) ? 1 : -1];
typedef char app_sensor_inlet_check[(APP_SENSOR_INLET == DRV_ADC_CH_INLET) ? 1 : -1];
typedef char app_sensor_outlet_check[(APP_SENSOR_OUTLET == DRV_ADC_CH_OUTLET) ? 1 : -1];
typedef char app_sensor_env_check[(APP_SENSOR_ENV == DRV_ADC_CH_ENV) ? 1 : -1];
typedef char app_sensor_reserved_check[(APP_SENSOR_RESERVED == DRV_ADC_CH_RESERVED) ? 1 : -1];

static rt_device_t     s_adc_dev = RT_NULL;   /* ADC 设备句柄 */
static rt_device_t     s_flow_dev = RT_NULL;  /* 流量设备句柄 */
static drv_adc_data_t  s_adc_data;            /* 最近一次 8 路温度快照 */
static uint16_t        s_flow_0p1lpm;         /* 最近一次流量，0.1L/min */

/* 按当前 P11 重新下发水温温度补偿（上电初始化、P11 修改、S5 恢复默认都会调用） */
void app_sensor_reapply_params(void)
{
    drv_adc_temp_adj_cmd_t adj;
    int16_t comp;

    comp = app_param_get_int16(PARAM_ID_P11);
    adj.value_c = (float)comp / 10.0f;
    if (comp > 0)
    {
        adj.mode = DRV_ADC_TEMP_ADJ_UP;
    }
    else if (comp < 0)
    {
        adj.mode = DRV_ADC_TEMP_ADJ_DOWN;
    }
    else
    {
        adj.mode    = DRV_ADC_TEMP_ADJ_NONE;
        adj.value_c = 0.0f;
    }

    if (s_adc_dev != RT_NULL)
    {
        (void)rt_device_control(s_adc_dev, DRV_ADC_CMD_SET_TEMP_ADJ, &adj);
    }
}

void app_sensor_init(void)
{
    s_adc_dev  = rt_device_find(DRV_ADC_DEV_NAME);
    s_flow_dev = rt_device_find(DRV_FLOW_DEV_NAME);

    if (s_adc_dev != RT_NULL)
    {
        if (rt_device_open(s_adc_dev, RT_DEVICE_OFLAG_RDONLY) != RT_EOK)
        {
            s_adc_dev = RT_NULL;
        }
    }

    if (s_flow_dev != RT_NULL)
    {
        if (rt_device_open(s_flow_dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
        {
            s_flow_dev = RT_NULL;
        }
    }

    /* P11 水温温度补偿：单位 0.1℃，正=上调，负=下调。
     * RT 驱动补偿量已改成 float 摄氏度，不再像裸机那样按 1℃ 取整丢精度。 */
    app_sensor_reapply_params();

    rt_memset(&s_adc_data, 0, sizeof(s_adc_data));
    for (uint32_t ch = 0U; ch < (uint32_t)DRV_ADC_CH_MAX; ch++)
    {
        s_adc_data.temp.temp_c[ch]   = 25.0f;
        s_adc_data.temp.temp_f[ch]   = 77.0f;
        s_adc_data.temp.raw_x100[ch] = 7700;
    }
    s_flow_0p1lpm = 0;
}

void app_sensor_tick_10ms(void)
{
    if (s_adc_dev == RT_NULL)
    {
        return;
    }

    /* 驱动内部 10ms 线程已经自动跑温度算法(SERVICE)；
     * 应用层只取快照，不能再重复调 DRV_ADC_CMD_SERVICE。 */
    (void)rt_device_control(s_adc_dev, DRV_ADC_CMD_GET_DATA, &s_adc_data);
}

int16_t app_sensor_get(app_sensor_ch_t ch)
{
    float   t;
    int32_t v;

    if (ch >= APP_SENSOR_MAX)
    {
        return 0;
    }

    if ((s_adc_data.temp.valid_mask & (rt_uint8_t)(1U << (rt_uint8_t)ch)) == 0U)
    {
        return 0;               /* 探头无效：返回 0，调用方必须先查 is_valid */
    }

    t = s_adc_data.temp.temp_c[ch];

    /* float 摄氏度 → int16 0.1℃，四舍五入 */
    v = (int32_t)(t * 10.0f + ((t >= 0.0f) ? 0.5f : -0.5f));

    if (v > 32767)
    {
        v = 32767;
    }
    if (v < -32768)
    {
        v = -32768;
    }

    return (int16_t)v;
}

bool app_sensor_is_valid(app_sensor_ch_t ch)
{
    if (ch >= APP_SENSOR_MAX)
    {
        return false;
    }

    return ((s_adc_data.temp.valid_mask & (rt_uint8_t)(1U << (rt_uint8_t)ch)) != 0U);
}

int16_t app_sensor_water_in(void)
{
    return app_sensor_get(APP_SENSOR_INLET);
}

uint16_t app_sensor_flow_0p1lpm(void)
{
#if (APP_FLOW_FAKE_REPORT_ENABLE != 0)
    /* 硬件水流量电路修改期间，对外上报固定虚假流量 */
    return APP_FLOW_FAKE_REPORT_0P1LPM;
#else
    return s_flow_0p1lpm;
#endif
}

void app_sensor_flow_tick_1s(void)
{
    drv_flow_channel_data_t ch_data;
    drv_flow_get_arg_t      arg;
    float                   lpm;
    int32_t                 v;

    if (s_flow_dev == RT_NULL)
    {
        return;
    }

    /* RT 驱动内部 1s 软定时器已经完成 CALC_ALL，应用层只读 CH1 当前结果，
     * 不要再调裸机的 CALC_ALL。 */
    arg.ch  = DRV_FLOW_CH_1;
    arg.out = &ch_data;
    if (rt_device_control(s_flow_dev, DRV_FLOW_CMD_GET_CHANNEL, &arg) != RT_EOK)
    {
        return;
    }

    lpm = ch_data.rate_lpm;
    if (lpm < 0.0f)
    {
        lpm = 0.0f;
    }

    v = (int32_t)(lpm * 10.0f + 0.5f);
    if (v < 0)
    {
        v = 0;
    }
    if (v > 65535)
    {
        v = 65535;
    }
    s_flow_0p1lpm = (uint16_t)v;
}