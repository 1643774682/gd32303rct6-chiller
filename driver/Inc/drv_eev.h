#ifndef __DRV_EEV_H__
#define __DRV_EEV_H__

#include <rtthread.h>
#include <rtdevice.h>

/*
 * 四相步进电子膨胀阀（EEV）驱动（注册为自定义 rt_device: "eev"）
 *
 * 硬件（推挽输出，50MHz，高电平导通对应相）：
 *   A = PC9，B = PA8，C = PA11，D = PA12
 *
 * 运动参数（与旧裸机 driver_eev.h/.c 保持一致）：
 *   - 全行程 500 步，开阀脉冲/死区 32 步；
 *   - 归零向关阀方向走 500+16=516 步（16 步堵转确认）；
 *   - 匀速步间隔 17ms（约 58.8pps），起步/收尾各 16 步线性斜坡（30ms -> 17ms）；
 *   - 到位后保持励磁 500ms，再四相全断；
 *   - 8 拍驱动表：A, AB, B, BC, C, CD, D, DA。
 *
 * RT-Thread 适配：
 *   - 1ms 节拍用 rt_timer 软定时器（周期 1ms，回调在 timer 线程），
 *     open 时启动、close 时停止；步进间隔 17ms，1ms 软件抖动在可接受范围内；
 *   - 状态机修改和 tick 处理都用短临界区保护；
 *   - 对外通过 rt_device open/close/read/control 操作，应用层不直接碰状态机。
 *
 * 使用方式：
 *   rt_device_t dev = rt_device_find(DRV_EEV_DEV_NAME);
 *   rt_device_open(dev, RT_DEVICE_OFLAG_RDWR);
 *   rt_device_control(dev, DRV_EEV_CMD_HOME, RT_NULL);        // 先归零
 *   rt_device_control(dev, DRV_EEV_CMD_SET_OPENING, &pct);    // 再设开度
 *   rt_device_control(dev, DRV_EEV_CMD_GET_INFO, &info);      // 查状态
 */

/* 设备注册名 */
#define DRV_EEV_DEV_NAME                "eev"

/* 行程常量 */
#define DRV_EEV_TOTAL_STEPS             (500U)      /* 全行程步数 */
#define DRV_EEV_OPEN_PULSE              (32U)       /* 开阀脉冲(死区补偿) */
#define DRV_EEV_HOME_EXTRA_STEPS        (16U)       /* 归零堵转确认步数 */
#define DRV_EEV_HOME_STEPS              (DRV_EEV_TOTAL_STEPS + DRV_EEV_HOME_EXTRA_STEPS)

/* 节拍常量 */
#define DRV_EEV_STEP_INTERVAL_MS        (17U)       /* 17ms ≈ 58.8pps */
#define DRV_EEV_RAMP_START_MS           (30U)       /* 起步/收尾斜坡起始间隔 30ms */
#define DRV_EEV_RAMP_STEPS              (16U)       /* 斜坡步数 */
#define DRV_EEV_HOLD_EXCITE_MS          (500U)      /* 到位保持励磁 500ms */
#define DRV_EEV_TICK_PERIOD_MS          (1U)        /* 软定时器节拍 1ms */

/* 方向 */
#define DRV_EEV_DIR_OPEN                (+1)        /* 正向：开阀 */
#define DRV_EEV_DIR_CLOSE               (-1)        /* 逆向：关阀 */

/* 状态机状态 */
typedef enum
{
    DRV_EEV_STATE_IDLE = 0,             /* 已初始化但未归零 */
    DRV_EEV_STATE_HOMING,               /* 归零中 */
    DRV_EEV_STATE_MOVING,               /* 定位中 */
    DRV_EEV_STATE_HOLD,                 /* 到位保持励磁，等待断电 */
    DRV_EEV_STATE_READY                 /* 已归零，静止 */
} drv_eev_state_t;

/* 运行信息（read 返回这个结构） */
typedef struct
{
    rt_uint16_t position;               /* 当前绝对步数，0=全关，500=全开 */
    rt_uint16_t target;                 /* 目标绝对步数 */
    rt_int16_t  remaining;              /* 剩余步数，带符号 */
    rt_uint16_t interval_ms;            /* 当前匀速步间隔 */
    rt_uint32_t total_steps;            /* 上电以来累计走步数 */
    rt_uint8_t  state;                  /* drv_eev_state_t */
    rt_uint8_t  homed;                  /* 1=位置可信 */
    rt_int8_t   dir;                    /* 方向 +/-1 */
    rt_uint8_t  phase_idx;              /* 当前 8 拍索引 0~7 */
} drv_eev_info_t;

/* control 命令字 */
#define DRV_EEV_CMD_HOME         (RT_DEVICE_CTRL_BASE(Miscellaneous) + 1) /* arg: RT_NULL */
#define DRV_EEV_CMD_SET_POSITION (RT_DEVICE_CTRL_BASE(Miscellaneous) + 2) /* arg: rt_uint16_t* (0~500) */
#define DRV_EEV_CMD_SET_OPENING  (RT_DEVICE_CTRL_BASE(Miscellaneous) + 3) /* arg: rt_uint8_t*  (0~100%) */
#define DRV_EEV_CMD_MOVE_STEPS   (RT_DEVICE_CTRL_BASE(Miscellaneous) + 4) /* arg: rt_int16_t*  (带符号) */
#define DRV_EEV_CMD_STOP         (RT_DEVICE_CTRL_BASE(Miscellaneous) + 5) /* arg: RT_NULL */
#define DRV_EEV_CMD_GET_INFO     (RT_DEVICE_CTRL_BASE(Miscellaneous) + 6) /* arg: drv_eev_info_t* */

/* 注册 "eev" 设备（内部初始化 1ms 软定时器，不启动）
 * 返回：RT_EOK 成功；负值为 RT-Thread 错误码 */
int drv_eev_init(void);

#endif /* __DRV_EEV_H__ */