#include "app_io.h"
#include "app_config.h"

#include <rtdevice.h>

#include "drv_pwm.h"
#include "drv_eev.h"
#include "drv_relay.h"

#define DBG_TAG    "app.io"
#define DBG_LVL    DBG_LOG
#include <rtdbg.h>

/* RT 设备句柄：水泵/风机 PWM 和 EEV 注册为 rt_device；继电器是轻量模块 */
static rt_device_t s_pump_dev = RT_NULL;
static rt_device_t s_fan_dev  = RT_NULL;
static rt_device_t s_eev_dev  = RT_NULL;

/* EEV 归零收尾标志 */
static bool s_eev_home_pending;

/* 查找并打开一个 rt_device */
static rt_device_t app_io_open_device(const char *name)
{
    rt_device_t dev = rt_device_find(name);

    if (dev == RT_NULL)
    {
        LOG_E("device %s not found", name);
        return RT_NULL;
    }

    if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
    {
        LOG_E("device %s open failed", name);
        return RT_NULL;
    }

    return dev;
}

int app_io_init(void)
{
    int ret = 0;

    s_pump_dev = app_io_open_device(DRV_PWM_DEV_NAME_PUMP);
    s_fan_dev  = app_io_open_device(DRV_PWM_DEV_NAME_FAN);
    s_eev_dev  = app_io_open_device(DRV_EEV_DEV_NAME);

    if ((s_pump_dev == RT_NULL) || (s_fan_dev == RT_NULL) || (s_eev_dev == RT_NULL))
    {
        ret = -1;
    }

    s_eev_home_pending = false;
    return ret;
}

/* ------------------------- 继电器 ------------------------- */
static void app_io_relay_set(drv_relay_channel_t ch, bool on)
{
    (void)drv_relay_set(ch, on ? 1U : 0U);
}

static bool app_io_relay_get(drv_relay_channel_t ch)
{
    rt_uint8_t on = 0U;

    if (drv_relay_get(ch, &on) != RT_EOK)
    {
        return false;
    }
    return (on != 0U);
}

/* ------------------------- 压缩机 ------------------------- */
void app_io_comp_set(bool on)
{
    app_io_relay_set(DRV_RELAY_CH_COMPRESSOR, on);
}

bool app_io_comp_is_on(void)
{
    return app_io_relay_get(DRV_RELAY_CH_COMPRESSOR);
}

/* ------------------------- AC 风机 ------------------------- */
void app_io_fan_set(bool on)
{
    app_io_relay_set(DRV_RELAY_CH_AC_FAN, on);
}

bool app_io_fan_is_on(void)
{
    return app_io_relay_get(DRV_RELAY_CH_AC_FAN);
}

/* ------------------------- 四通阀 ------------------------- */
/* 四通阀和裸机一致，复用 "fan_pwm" 设备的 PWR 输出(CTRL 引脚)，
 * 不占用风机 PWM 通道；COOL 得电，HEAT 失电。 */
void app_io_valve_set(app_mode_t mode)
{
    rt_uint32_t power;

    if (s_fan_dev == RT_NULL)
    {
        return;
    }

    power = (mode == APP_MODE_COOL) ? 1U : 0U;
    (void)rt_device_control(s_fan_dev, DRV_PWM_CMD_SET_POWER, &power);
}

app_mode_t app_io_valve_readback(void)
{
    drv_pwm_info_t info;

    if (s_fan_dev == RT_NULL)
    {
        return APP_MODE_HEAT;
    }

    rt_memset(&info, 0, sizeof(info));
    if (rt_device_control(s_fan_dev, DRV_PWM_CMD_GET_INFO, &info) != RT_EOK)
    {
        return APP_MODE_HEAT;
    }

    return (info.power_on != 0U) ? APP_MODE_COOL : APP_MODE_HEAT;
}

/* ------------------------- EEV ------------------------- */
/* 0.1P 单位：3500 = 350.0P = 350 步，全行程 500 步 */
void app_io_eev_set(uint16_t open_0p1p)
{
    drv_eev_info_t info;
    rt_uint32_t    position;
    rt_uint16_t    pos;

    if (s_eev_dev == RT_NULL)
    {
        return;
    }

    /* 走步中/归零中不打断 */
    if (rt_device_control(s_eev_dev, DRV_EEV_CMD_GET_INFO, &info) != RT_EOK)
    {
        return;
    }

    if ((info.state == DRV_EEV_STATE_MOVING) || (info.state == DRV_EEV_STATE_HOMING))
    {
        return;
    }

    if (info.homed == 0U)
    {
        return;
    }

    position = (rt_uint32_t)open_0p1p / 10U;
    if (position > DRV_EEV_TOTAL_STEPS)
    {
        position = DRV_EEV_TOTAL_STEPS;
    }

    pos = (rt_uint16_t)position;
    (void)rt_device_control(s_eev_dev, DRV_EEV_CMD_SET_POSITION, &pos);
}

/* 业务层统一用 P 表达开度 */
void app_io_eev_set_p(float open_p)
{
    int32_t v;

    v = (int32_t)(open_p * 10.0f + 0.5f);       /* 四舍五入到 0.1P */
    if (v < 0)
    {
        v = 0;
    }
    if (v > 4800)
    {
        v = 4800;
    }

    app_io_eev_set((uint16_t)v);
}

void app_io_eev_stop(void)
{
    if (s_eev_dev == RT_NULL)
    {
        return;
    }

    (void)rt_device_control(s_eev_dev, DRV_EEV_CMD_STOP, RT_NULL);
}

/* EEV 归零：异步，约 9s */
void app_io_eev_home(void)
{
    drv_eev_info_t info;

    if (s_eev_dev == RT_NULL)
    {
        return;
    }

    if (rt_device_control(s_eev_dev, DRV_EEV_CMD_GET_INFO, &info) != RT_EOK)
    {
        return;
    }

    if ((info.homed != 0U) ||
        (info.state == DRV_EEV_STATE_HOMING) ||
        (info.state == DRV_EEV_STATE_MOVING))
    {
        return;
    }

    if (rt_device_control(s_eev_dev, DRV_EEV_CMD_HOME, RT_NULL) == RT_EOK)
    {
        s_eev_home_pending = true;
    }
}

/* 10ms 执行器服务：归零完成后自动补 350P 待机开度 */
void app_io_tick_10ms(void)
{
    drv_eev_info_t info;

    if (s_eev_home_pending == false)
    {
        return;
    }

    if (s_eev_dev == RT_NULL)
    {
        return;
    }

    if (rt_device_control(s_eev_dev, DRV_EEV_CMD_GET_INFO, &info) != RT_EOK)
    {
        return;
    }

    if ((info.state == DRV_EEV_STATE_HOMING) || (info.state == DRV_EEV_STATE_MOVING))
    {
        return;
    }

    if (info.homed == 0U)
    {
        return;
    }

    s_eev_home_pending = false;
    app_io_eev_set_p(APP_EEV_STANDBY_P);
}

/* ------------------------- 水泵 ------------------------- */
void app_io_pump_start(uint8_t duty_percent)
{
    drv_pwm_start_arg_t arg;

    if (s_pump_dev == RT_NULL)
    {
        return;
    }
    if (duty_percent > 100U)
    {
        return;
    }

    /* 业务与裸机 mw_port 对齐：0% = 停机断 24V，1~100% 夹到 99% 上限 */
    if (duty_percent == 0U)
    {
        app_io_pump_stop();
        return;
    }
    if (duty_percent > APP_PWM_DUTY_MAX)
    {
        duty_percent = APP_PWM_DUTY_MAX;
    }

    arg.freq_hz      = APP_PUMP_DEFAULT_FREQ_HZ;
    arg.duty_percent = duty_percent;
    (void)rt_device_control(s_pump_dev, DRV_PWM_CMD_START, &arg);
}

void app_io_pump_stop(void)
{
    if (s_pump_dev == RT_NULL)
    {
        return;
    }

    (void)rt_device_control(s_pump_dev, DRV_PWM_CMD_STOP, RT_NULL);
}

bool app_io_pump_is_on(void)
{
    drv_pwm_info_t info;

    if (s_pump_dev == RT_NULL)
    {
        return false;
    }

    if (rt_device_control(s_pump_dev, DRV_PWM_CMD_GET_INFO, &info) != RT_EOK)
    {
        return false;
    }

    return (info.running != 0U);
}

/* C06 水泵当前转速：读 PWM 驱动实际 running/duty_percent，停泵返回 0 */
uint8_t app_io_pump_get_duty(void)
{
    drv_pwm_info_t info;

    if (s_pump_dev == RT_NULL)
    {
        return 0U;
    }

    rt_memset(&info, 0, sizeof(info));
    if (rt_device_control(s_pump_dev, DRV_PWM_CMD_GET_INFO, &info) != RT_EOK)
    {
        return 0U;
    }
    if (info.running == 0U)
    {
        return 0U;
    }

    return info.duty_percent;
}

/* ------------------------- 臭氧 ------------------------- */
void app_io_ozone_set(bool on)
{
    app_io_relay_set(DRV_RELAY_CH_OZONE, on);
}

bool app_io_ozone_is_on(void)
{
    return app_io_relay_get(DRV_RELAY_CH_OZONE);
}

/* ------------------------- 上电安全输出 ------------------------- */
void app_io_safe_init(uint8_t pump_duty)
{
    app_io_comp_set(false);
    app_io_fan_set(false);
    app_io_valve_set(APP_MODE_HEAT);
    app_io_pump_start(pump_duty);
}

bool app_io_eev_is_moving(void)
{
    drv_eev_info_t info;

    if (s_eev_dev == RT_NULL)
    {
        return false;
    }

    if (rt_device_control(s_eev_dev, DRV_EEV_CMD_GET_INFO, &info) != RT_EOK)
    {
        return false;
    }

    return (info.state == DRV_EEV_STATE_MOVING) || (info.state == DRV_EEV_STATE_HOMING);
}

bool app_io_eev_is_ready(void)
{
    drv_eev_info_t info;

    if (s_eev_dev == RT_NULL)
    {
        return false;
    }

    if (rt_device_control(s_eev_dev, DRV_EEV_CMD_GET_INFO, &info) != RT_EOK)
    {
        return false;
    }

    if (info.homed == 0U)
    {
        return false;
    }
    if ((info.state == DRV_EEV_STATE_MOVING) || (info.state == DRV_EEV_STATE_HOMING))
    {
        return false;
    }

    return true;
}

uint16_t app_io_eev_position(void)
{
    drv_eev_info_t info;

    if (s_eev_dev == RT_NULL)
    {
        return 0;
    }

    if (rt_device_control(s_eev_dev, DRV_EEV_CMD_GET_INFO, &info) != RT_EOK)
    {
        return 0;
    }

    if (info.homed == 0U)
    {
        return 0;
    }

    return (uint16_t)info.position;
}