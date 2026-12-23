#include "app_params.h"
#include "drv_flash.h"

static drv_flash_params_t s_params;      /* 当前参数 RAM 快照，下标 = id - 1 */
static bool               s_dirty;       /* 1=有未落盘的修改 */
static uint32_t           s_dirty_ms;    /* 脏状态已持续的时间（ms） */

/* 脏状态持续多久后落盘：3 秒
 * 主机改参数一般是一串连续动作，3 秒足够把一串写完再统一保存 */
#define APP_PARAMS_SAVE_DELAY_MS    (3000U)

void app_params_init(void)
{
    int ret;

    /* drv_flash_load 内部：默认值铺底 → TLV 覆盖 → 越界 clamp → 未知 id 跳过
     * 返回 DRV_FLASH_EMPTY 表示两页都没有有效记录（首次上电/双页损坏），
     * 此时 s_params 已经是默认值，主动写一条记录建立基线 */
    ret = drv_flash_load(&s_params);
    if (ret == DRV_FLASH_EMPTY)
    {
        (void)drv_flash_save(&s_params);
    }

    s_dirty    = false;
    s_dirty_ms = 0;
}

int16_t app_param_get_int16(param_id_t id)
{
    if ((id == PARAM_ID_NONE) || (id > PARAM_ID_LAST))
    {
        return 0;
    }

    return s_params.p[(uint16_t)id - 1U];
}

void app_param_set_int16(param_id_t id, int16_t value)
{
    if ((id == PARAM_ID_NONE) || (id > PARAM_ID_LAST))
    {
        return;
    }

    /* clamp 双保险：Modbus 桥已经用 drv_param_value_ok() 拒过越界值，
     * 这里再夹一次，防止其它调用路径（调试口/业务逻辑）写进非法值 */
    s_params.p[(uint16_t)id - 1U] = drv_param_clamp(id, value);

    s_dirty    = true;
    s_dirty_ms = 0;             /* 每次修改都重置防抖窗口 */
}

bool app_params_is_dirty(void)
{
    return s_dirty;
}

void app_params_tick_1s(void)
{
    if (s_dirty == false)
    {
        return;
    }

    s_dirty_ms += 1000U;
    if (s_dirty_ms >= APP_PARAMS_SAVE_DELAY_MS)
    {
        (void)drv_flash_save(&s_params);
        s_dirty    = false;
        s_dirty_ms = 0;
    }
}

void app_params_save_now(void)
{
    (void)drv_flash_save(&s_params);
    s_dirty    = false;
    s_dirty_ms = 0;
}

void app_params_restore_default(void)
{
    /* 整套恢复默认：直接铺默认值 + 强制写一条新记录
     * 用 save_force 是因为默认值可能和当前值相同，
     * 普通 save 会因"内容相同"跳过，导致 Flash 里还是旧记录 */
    drv_param_fill_defaults(s_params.p, PARAM_NUM);
    (void)drv_flash_save_force(&s_params);

    s_dirty    = false;
    s_dirty_ms = 0;
}