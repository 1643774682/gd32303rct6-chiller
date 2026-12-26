#ifndef __DRV_FLASH_H__
#define __DRV_FLASH_H__

#include <rtthread.h>
#include "drv_param.h"



#define DRV_FLASH_PAGE_SIZE          (0x800UL)                           //2KB 页
#define DRV_FLASH_PAGE_A_ADDR        (0x0803F000UL)                      //第 126 页
#define DRV_FLASH_PAGE_B_ADDR        (0x0803F800UL)                      //第 127 页(最后一页)
#define DRV_FLASH_CODE_END_ADDR      (0x0803F000UL)                      //固件占用区上界

#define DRV_FLASH_PARAM_NUM          (PARAM_NUM)                         //参数个数,等价于 PARAM_NUM

#define DRV_FLASH_MAGIC              (0x4D524150UL)                      //魔数 "PARM"
#define DRV_FLASH_FORMAT             (2U)                                //记录格式版本:2=新协议P01~P35；旧format=1记录判废，不迁移

#define DRV_FLASH_SLOT_SIZE          (256U)                              //固定槽位大小
#define DRV_FLASH_RECORD_HEAD        (12U)                               //magic4+format2+len2+seq4
#define DRV_FLASH_ENTRY_SIZE         (4U)                                //{uint16 id; int16 value;}
#define DRV_FLASH_RECORD_MAX         (DRV_FLASH_RECORD_HEAD + \
                                     (PARAM_NUM * DRV_FLASH_ENTRY_SIZE) + 4U)
#define DRV_FLASH_SLOTS_PER_PAGE     (DRV_FLASH_PAGE_SIZE / DRV_FLASH_SLOT_SIZE)

/* 地址布局的编译期检查 */
#if ((DRV_FLASH_PAGE_A_ADDR + DRV_FLASH_PAGE_SIZE) != DRV_FLASH_PAGE_B_ADDR)
#error "drv_flash: PAGE_A/PAGE_B address layout mismatch"
#endif

#if ((DRV_FLASH_PAGE_B_ADDR + DRV_FLASH_PAGE_SIZE) != 0x08040000UL)
#error "drv_flash: PAGE_B is not the last 2KB page of 256KB flash"
#endif

#if (DRV_FLASH_RECORD_MAX > DRV_FLASH_SLOT_SIZE)
#error "drv_flash: PARAM_NUM too large for 256-byte slot"
#endif

#if ((DRV_FLASH_SLOT_SIZE % 4U) != 0U)
#error "drv_flash: slot size must be 4-byte aligned"
#endif

/* 返回值 */
#define DRV_FLASH_OK                 (0)
#define DRV_FLASH_EMPTY              (-1)    /* 没有任何有效记录 */
#define DRV_FLASH_ERR_PARAM          (-2)    /* 空指针/地址或长度非法 */
#define DRV_FLASH_ERR_STATE          (-3)    /* 驱动未初始化(保留) */
#define DRV_FLASH_ERR_IO             (-4)    /* FMC 擦除/编程失败 */
#define DRV_FLASH_ERR_VERIFY         (-5)    /* 写完回读不一致 */

/* RAM 快照:下标 = 参数 id - 1,与 drv_flash_params_t 完全一致
 * 注意是 int16_t:P04/P06/P11/P18~P25/P31/P34 都可能为负 */
typedef struct
{
    int16_t p[PARAM_NUM];
} drv_flash_params_t;

/* 诊断信息 */
typedef struct
{
    uint8_t  valid;                 /* 1=存在有效记录,0=无有效记录 */
    uint8_t  active_page;           /* 0=A页,1=B页,0xFF=无有效记录 */
    uint16_t param_count;           /* 最新记录里的参数条数 */

    uint32_t latest_seq;            /* 当前最新记录的 seq */
    uint32_t page_a_records;        /* A页非空白槽数量 */
    uint32_t page_b_records;        /* B页非空白槽数量 */

    uint32_t save_count;            /* 累计成功写入的记录数 */
    uint32_t skip_count;            /* 累计因参数相同而跳过的保存次数 */
    uint32_t erase_count;           /* 累计成功擦除页次数 */
    uint32_t crc_error_count;       /* 当前两页中 CRC/格式无效的槽数 */
    uint32_t verify_error_count;    /* 累计回读校验失败次数 */

    int32_t  last_error;            /* 最近一次 API 返回值,0=成功 */
} drv_flash_info_t;

/* 初始化:扫描 A/B 两页刷新内部状态 */
int drv_flash_init(void);

/* 读取参数
 * 先用参数字典的默认值铺满,再用 Flash 里的 TLV 覆盖:
 * 记录里缺的 id 保持默认值,越界的值 clamp,多余/未知的 id 直接跳过。
 * 返回 DRV_FLASH_EMPTY 时 params 里也是整套默认值(可以直接用)。 */
int drv_flash_load(drv_flash_params_t *params);

/* 保存参数(与最新记录完全相同则跳过) */
int drv_flash_save(const drv_flash_params_t *params);

/* 强制保存参数(S5 恢复默认用,值相同也写一条) */
int drv_flash_save_force(const drv_flash_params_t *params);

/* 获取诊断信息 */
const drv_flash_info_t *drv_flash_get_info(void);

#endif /* __DRV_FLASH_H__ */
