#ifndef __DRV_DOG_H__
#define __DRV_DOG_H__

#include <rtthread.h>

/*
 * 独立看门狗驱动（GD32F30x FWDGT）
 *
 * 硬件参数与裸机工程 driver_dog.c 对齐：
 *   IRC40K 典型 40kHz，256 分频，12 位重装值 4095
 *   典型超时 = 4096 * 256 / 40000 = 26.214s
 *   最坏情况（IRC40K 上限 60kHz）最小超时约 17.48s
 *
 * 与裸机的区别：
 *   裸机 Driver_dog_init() 只调用 fwdgt_config()，而标准库 fwdgt_config()
 *   并不会写 FWDGT_KEY_ENABLE，所以裸机实际上没有把看门狗启动起来。
 *   RT 版本显式调用 fwdgt_enable()，让看门狗真正工作；调试暂停时通过
 *   DBG_FWDGT_HOLD 冻结计数，不影响断点调试。
 */

#define DRV_DOG_IRC_TYP_HZ              (40000U)
#define DRV_DOG_PSC_DIV                 (256U)
#define DRV_DOG_RELOAD                  (4095U)

#define DRV_DOG_TIMEOUT_TYP_MS          (26214U)    /* 典型超时 */
#define DRV_DOG_TIMEOUT_MIN_MS          (17476U)    /* 最坏最小超时 */
#define DRV_DOG_FEED_PERIOD_MS          (1000U)     /* RT 侧 1s 喂一次，余量充足 */

#define DRV_DOG_OK                      (0)
#define DRV_DOG_ERR_CONFIG              (-1)
#define DRV_DOG_ERR_STATE               (-2)

#define DRV_DOG_CMD_FEED                (1)         /* 预留控制命令，可不用 */

typedef struct
{
    rt_uint32_t timeout_typ_ms;
    rt_uint32_t timeout_min_ms;
    rt_uint32_t feed_period_ms;
    rt_uint32_t feed_count;
    rt_uint8_t  inited;
    rt_uint8_t  enabled;
} drv_dog_info_t;

/* 初始化并启动独立看门狗；重复调用返回 DRV_DOG_ERR_STATE */
int  drv_dog_init(void);

/* 喂狗；未初始化时安全返回 */
void drv_dog_feed(void);

/* 获取运行信息（拷贝） */
void drv_dog_get_info(drv_dog_info_t *info);

#endif /* __DRV_DOG_H__ */