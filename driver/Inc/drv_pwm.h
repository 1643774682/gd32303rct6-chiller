#ifndef __DRV_PWM_H__
#define __DRV_PWM_H__



//头文件
#include <rtthread.h>
#include <rtdevice.h>
#include <rttypes.h>


//设备名
#define DRV_PWM_DEV_NAME_PUMP "pump_pwm"
#define DRV_PWM_DEV_NAME_FAN "fan_pwm"

//逻辑通道
typedef enum
{
    DRV_PWM_CH_PUMP = 0,                        //水泵:PA0 CTRL + PA1/TIMER1_CH1 PWM
    DRV_PWM_CH_FAN,                             //风机:PB13 CTRL + PC7/TIMER2_CH1 PWM

    DRV_PWM_CH_MAX                              //通道总数
}drv_pwm_channel_t;



//参数常量  
#define DRV_PWM_DUTY_MAX (100U)                 //占空比满量程
#define DRV_PWM_DEFAULT_FREQ_HZ (1000U)         //首次上电默认频率1000HZ
#define DRV_PWM_POWER_ON_DELAY_MS (10U)         //CTRL给24V后等待10ms再给PWM



//影子状态
typedef struct
{
    rt_uint32_t freq_hz;            //实际频率
    rt_uint32_t period;             //ARR
    rt_uint32_t compare;            //CCR
    rt_uint16_t prescaler;          //PSC
    rt_uint8_t  duty_percent;       //目标占空比
    rt_uint8_t  power_on;           //Ctrl
    rt_uint8_t  running;            //定时器是否正在输出:1=是,0=否
    rt_uint32_t switch_count;       //启停次数,诊断用
}drv_pwm_info_t;



//DRV_PWM_CMD_START参数
typedef struct
{
    rt_uint32_t freq_hz;            //0=沿用当前频率
    rt_uint8_t duty_percent;        //0~100
}drv_pwm_start_arg_t;



//control命令字
#define DRV_PWM_CMD_SET_FREQ    (RT_DEVICE_CTRL_BASE(PWM) + 1)  //arg: rt_uint32_t* 目标频率Hz
#define DRV_PWM_CMD_GET_FREQ    (RT_DEVICE_CTRL_BASE(PWM) + 2)  //arg: rt_uint32_t* 返回实际频率
#define DRV_PWM_CMD_START       (RT_DEVICE_CTRL_BASE(PWM) + 3)  //arg: drv_pwm_start_arg_t*
#define DRV_PWM_CMD_STOP        (RT_DEVICE_CTRL_BASE(PWM) + 4)  //arg: RT_NULL
#define DRV_PWM_CMD_SET_POWER   (RT_DEVICE_CTRL_BASE(PWM) + 5)  //arg: rt_uint32_t* 1=给24V,0=断24V
#define DRV_PWM_CMD_GET_INFO    (RT_DEVICE_CTRL_BASE(PWM) + 6)  //arg: drv_pwm_info_t*



//注册
int drv_pwm_init(void);

//故障/急停
void drv_pwm_all_off(void);


#endif /* __DRV_PWM_H__ */




