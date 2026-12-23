#include "drv_dog.h"
#include "gd32f30x.h"
#include "gd32f30x_dbg.h"
#include "gd32f30x_fwdgt.h"

#define DBG_TAG "drv.dog"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

static rt_uint8_t s_dog_inited = 0U;
static rt_uint32_t s_dog_feed_count = 0U;

int drv_dog_init(void)
{
    ErrStatus st;

    if (s_dog_inited != 0U)
    {
        return DRV_DOG_ERR_STATE;
    }

    /* 调试器暂停内核时冻结看门狗，避免断点调试被复位 */
    dbg_periph_enable(DBG_FWDGT_HOLD);

    /* 写保护 -> 配置 PSC/RLD -> 关写保护 */
    st = fwdgt_config(DRV_DOG_RELOAD, FWDGT_PSC_DIV256);
    fwdgt_write_disable();

    if (st != SUCCESS)
    {
        LOG_E("fwdgt_config failed");
        return DRV_DOG_ERR_CONFIG;
    }

    /* 裸机漏掉了这一步；RT 版本真正启动独立看门狗 */
    fwdgt_enable();
    fwdgt_counter_reload();

    s_dog_feed_count = 0U;
    s_dog_inited = 1U;

    LOG_I("fwdgt enabled, typ=%ums min=%ums",
          (unsigned int)DRV_DOG_TIMEOUT_TYP_MS,
          (unsigned int)DRV_DOG_TIMEOUT_MIN_MS);
    return DRV_DOG_OK;
}

void drv_dog_feed(void)
{
    if (s_dog_inited == 0U)
    {
        return;
    }

    fwdgt_counter_reload();
    if (s_dog_feed_count < 0xFFFFFFFFUL)
    {
        s_dog_feed_count++;
    }
}

void drv_dog_get_info(drv_dog_info_t *info)
{
    if (info == RT_NULL)
    {
        return;
    }

    info->timeout_typ_ms = DRV_DOG_TIMEOUT_TYP_MS;
    info->timeout_min_ms = DRV_DOG_TIMEOUT_MIN_MS;
    info->feed_period_ms = DRV_DOG_FEED_PERIOD_MS;
    info->feed_count     = s_dog_feed_count;
    info->inited         = s_dog_inited;
    info->enabled        = s_dog_inited;
}