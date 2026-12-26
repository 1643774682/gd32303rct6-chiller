#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

/* 10ms 调度节拍 */
#define APP_TICK_MS                 10U

/* 压缩机最小运行时间 60s：从合闸瞬间算 */
#define APP_RUN_MIN_MS              60000UL

/* 到温停机后的压缩机最小停机时间 90s */
#define APP_STOP_MIN_MS             90000UL

/* 换向平衡 120s：四通阀保持原位 */
#define APP_BALANCE_MS              120000UL

/* 四通阀动作后稳定 90s */
#define APP_VALVE_SETTLE_MS         90000UL

/* 风机先转 5s */
#define APP_FAN_PRE_MS              5000UL

/* 待机 5min 同模式重判 */
#define APP_IDLE_RECHECK_MS         300000UL

/* 停止流程：压缩机停后等 120s 再拉阀 */
#define APP_STOP_BALANCE_MS         120000UL

/* EEV 待机开度 350.0P */
#define APP_EEV_STANDBY_P           350.0f
#define APP_EEV_STANDBY_0P1P        3500U

/* 设定温度默认值 5.0℃（0.1℃ 单位，按新协议 S1 默认 50） */
#define APP_TSET_DEFAULT            50

/* 协议规定的设定温度上下限（0.1℃ 单位）：2.8~40.0℃ */
#define APP_TSET_PROTO_MIN          28
#define APP_TSET_PROTO_MAX          400

/* S3 水泵转速默认值（%） */
#define APP_PUMP_DUTY_DEFAULT       50U

/* C11 软件版本（新协议固定 uint16 上报 1） */
#define APP_SOFTWARE_VERSION        1U

/* 水泵默认 PWM 频率 */
#define APP_PUMP_DEFAULT_FREQ_HZ    1000U

/* 业务占空比上限：与裸机 MW_PWM_DUTY_MAX 一致，0~99，0 表示停机断 24V */
#define APP_PWM_DUTY_MAX            99U

/* 水流保护开关：
 * 裸机 app_protect.c 因"硬件水流量电路设计问题"强制 flow=0xFFFF 绕过了水流保护。
 * 这里默认保持和裸机一致(0)，等硬件流量电路确认后改成 1 即可启用真实流量保护。 */
#ifndef APP_FLOW_PROTECT_ENABLE
#define APP_FLOW_PROTECT_ENABLE     0
#endif

/* 硬件水流量电路修改期间，上位机读取 C05 时固定上报虚假流量。
 * 单位 0.1L/min：200 = 20.0L/min。电路修好后把 ENABLE 改为 0 即恢复真实值。 */
#ifndef APP_FLOW_FAKE_REPORT_ENABLE
#define APP_FLOW_FAKE_REPORT_ENABLE 1
#endif
#ifndef APP_FLOW_FAKE_REPORT_0P1LPM
#define APP_FLOW_FAKE_REPORT_0P1LPM 200U    /* 上位机显示 20.0 L/min */
#endif
#ifndef APP_FLOW_FAKE_PROTECT_0P1LPM
#define APP_FLOW_FAKE_PROTECT_0P1LPM 0xFFFFU /* 故障判断用假值，必然大于 P02 阈值，防止流量故障停机 */
#endif

#endif /* __APP_CONFIG_H__ */