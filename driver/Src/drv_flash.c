#include "drv_flash.h"
#include "gd32f30x.h"



#define FLASH_HEAD_SIZE     (DRV_FLASH_RECORD_HEAD)

/* 内部状态 */
static drv_flash_info_t s_flash_info;
static rt_bool_t s_flash_inited = RT_FALSE;

/* 打包/解包用的临时缓冲,2 个槽大小足够(构建 + 读取对齐) */
static uint8_t s_flash_buf[DRV_FLASH_SLOT_SIZE];

/* RT 版本新增互斥锁：裸机是单主循环，RT 可能由控制线程/Modbus 线程
 * 同时触发保存或读取，必须串行化对 s_flash_buf 和 FMC 的访问。 */
static struct rt_mutex s_flash_lock;
static rt_bool_t s_flash_lock_inited = RT_FALSE;

static void flash_lock_ensure(void)
{
    if (!s_flash_lock_inited)
    {
        if (rt_mutex_init(&s_flash_lock, "drv_flash", RT_IPC_FLAG_PRIO) == RT_EOK)
        {
            s_flash_lock_inited = RT_TRUE;
        }
    }
}

/* 判断 seq a 是否在 b 之后(处理 uint32 回绕) */
static rt_bool_t flash_seq_after(uint32_t a, uint32_t b)
{
    uint32_t diff = a - b;

    return ((diff != 0U) && (diff < 0x80000000UL));
}

/* CRC32(与裸机原版一致:初始 0xFFFFFFFF,多项式 0xEDB88320,输出取反) */
static uint32_t flash_crc32(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t bit;

    while (len > 0U)
    {
        crc ^= (uint32_t)(*p);

        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1U) != 0U)
            {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1;
            }
        }

        p++;
        len--;
    }

    return ~crc;
}

/* 按小端读 16 位 */
static uint16_t flash_rd16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 按小端读 32 位 */
static uint32_t flash_rd32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

/* 按小端写 16 位 */
static void flash_wr16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

/* 按小端写 32 位 */
static void flash_wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

/* 取一条记录的 payload 长度,非法返回 0 */
static uint16_t flash_payload_len(const uint8_t *rec)
{
    uint16_t len = flash_rd16(rec + 6U);

    if ((len == 0U) ||
        ((len % DRV_FLASH_ENTRY_SIZE) != 0U) ||
        (len > (PARAM_NUM * DRV_FLASH_ENTRY_SIZE)))
    {
        return 0U;
    }

    return len;
}

/* 判断一个槽里的记录是否完整有效(magic/format/length/CRC 全对) */
static rt_bool_t flash_record_valid(const uint8_t *rec)
{
    uint16_t len;

    if (flash_rd32(rec) != DRV_FLASH_MAGIC)
    {
        return RT_FALSE;
    }

    if (flash_rd16(rec + 4U) != DRV_FLASH_FORMAT)
    {
        return RT_FALSE;
    }

    len = flash_payload_len(rec);

    if (len == 0U)
    {
        return RT_FALSE;
    }

    if (flash_rd32(rec + FLASH_HEAD_SIZE + len) !=
        flash_crc32(rec, (uint32_t)FLASH_HEAD_SIZE + (uint32_t)len))
    {
        return RT_FALSE;
    }

    return RT_TRUE;
}

/* 记录地址属于哪一页,非 A/B 页返回 0 */
static uint32_t flash_page_of(const uint8_t *rec)
{
    uint32_t addr = (uint32_t)rec;

    if ((addr >= DRV_FLASH_PAGE_A_ADDR) &&
        (addr < (DRV_FLASH_PAGE_A_ADDR + DRV_FLASH_PAGE_SIZE)))
    {
        return DRV_FLASH_PAGE_A_ADDR;
    }

    if ((addr >= DRV_FLASH_PAGE_B_ADDR) &&
        (addr < (DRV_FLASH_PAGE_B_ADDR + DRV_FLASH_PAGE_SIZE)))
    {
        return DRV_FLASH_PAGE_B_ADDR;
    }

    return 0U;
}

/* 页内第 idx 个槽的地址 */
static uint32_t flash_slot_addr(uint32_t page, uint32_t idx)
{
    return page + (idx * DRV_FLASH_SLOT_SIZE);
}

/* 槽是否全 0xFF(只有全空才能直接编程,否则必须先擦页) */
static rt_bool_t flash_slot_blank(uint32_t addr)
{
    const uint32_t *p = (const uint32_t *)addr;
    uint32_t i;

    for (i = 0U; i < (DRV_FLASH_SLOT_SIZE / 4U); i++)
    {
        if (p[i] != 0xFFFFFFFFUL)
        {
            return RT_FALSE;
        }
    }

    return RT_TRUE;
}

/* 扫描一页:遇到空白槽即停(记录按槽顺序写),
 * 返回最后一个有效记录,统计非空白槽数和坏记录数 */
static const uint8_t *flash_scan_page(uint32_t page,
                                      uint32_t *records,
                                      uint32_t *crc_errors)
{
    const uint8_t *last = RT_NULL;
    const uint8_t *rec;
    uint32_t i;
    uint32_t count = 0U;
    uint32_t errors = 0U;

    for (i = 0U; i < DRV_FLASH_SLOTS_PER_PAGE; i++)
    {
        rec = (const uint8_t *)flash_slot_addr(page, i);

        /* 空白槽:后面不可能再有记录 */
        if (flash_rd32(rec) == 0xFFFFFFFFUL)
        {
            break;
        }

        count++;

        if (!flash_record_valid(rec))
        {
            errors++;
            continue;
        }

        last = rec;
    }

    if (records != RT_NULL)
    {
        *records = count;
    }

    if (crc_errors != RT_NULL)
    {
        *crc_errors = errors;
    }

    return last;
}

/* 在 A/B 两页中找 seq 最大的有效记录,并回填它所在页 */
static const uint8_t *flash_find_latest(uint32_t *active_page)
{
    const uint8_t *a;
    const uint8_t *b;
    const uint8_t *latest;

    a = flash_scan_page(DRV_FLASH_PAGE_A_ADDR, RT_NULL, RT_NULL);
    b = flash_scan_page(DRV_FLASH_PAGE_B_ADDR, RT_NULL, RT_NULL);

    if (a == RT_NULL)
    {
        latest = b;
    }
    else if (b == RT_NULL)
    {
        latest = a;
    }
    else
    {
        latest = flash_seq_after(flash_rd32(b + 8U), flash_rd32(a + 8U)) ? b : a;
    }

    if ((latest != RT_NULL) && (active_page != RT_NULL))
    {
        *active_page = flash_page_of(latest);
    }

    return latest;
}

/* 找页内第一个全空槽,返回槽地址;没有返回 0 */
static uint32_t flash_blank_slot(uint32_t page)
{
    uint32_t i;
    uint32_t addr;

    for (i = 0U; i < DRV_FLASH_SLOTS_PER_PAGE; i++)
    {
        addr = flash_slot_addr(page, i);

        if (flash_slot_blank(addr))
        {
            return addr;
        }
    }

    return 0U;
}

/* 清除 bank0 的 FMC 结束/错误标志 */
static void flash_clear_fmc_flags(void)
{
    fmc_flag_clear(FMC_FLAG_BANK0_END |
                   FMC_FLAG_BANK0_PGERR |
                   FMC_FLAG_BANK0_WPERR);
}

/* 把一条记录按 32 位字写入 Flash,并回读校验 */
static int flash_program_record(uint32_t addr, const uint8_t *rec, uint16_t used_len)
{
    uint32_t words[DRV_FLASH_SLOT_SIZE / 4U];
    uint32_t word_count;
    fmc_state_enum state;
    uint32_t i;

    if ((rec == RT_NULL) || (used_len == 0U) || (used_len > DRV_FLASH_SLOT_SIZE))
    {
        return DRV_FLASH_ERR_PARAM;
    }

    if ((addr < DRV_FLASH_PAGE_A_ADDR) ||
        ((addr + DRV_FLASH_SLOT_SIZE) >
         (DRV_FLASH_PAGE_B_ADDR + DRV_FLASH_PAGE_SIZE)) ||
        ((addr % 4U) != 0U))
    {
        return DRV_FLASH_ERR_PARAM;
    }

    /* 只写用到的部分,后面保持 0xFF(擦除态) */
    word_count = ((uint32_t)used_len + 3U) / 4U;
    rt_memset(words, 0xFF, sizeof(words));
    rt_memcpy(words, rec, used_len);

    fmc_unlock();
    flash_clear_fmc_flags();

    for (i = 0U; i < word_count; i++)
    {
        state = fmc_word_program(addr + (i * 4U), words[i]);

        if (state != FMC_READY)
        {
            fmc_lock();
            return DRV_FLASH_ERR_IO;
        }
    }

    flash_clear_fmc_flags();
    fmc_lock();

    /* 回读比对 */
    if (rt_memcmp((const void *)addr, words, word_count * 4U) != 0)
    {
        s_flash_info.verify_error_count++;
        return DRV_FLASH_ERR_VERIFY;
    }

    s_flash_info.save_count++;
    return DRV_FLASH_OK;
}

/* 擦除一个参数页(只允许 A/B 页地址) */
static int flash_erase_page(uint32_t page)
{
    fmc_state_enum state;

    if ((page != DRV_FLASH_PAGE_A_ADDR) &&
        (page != DRV_FLASH_PAGE_B_ADDR))
    {
        return DRV_FLASH_ERR_PARAM;
    }

    fmc_unlock();
    flash_clear_fmc_flags();

    state = fmc_page_erase(page);

    flash_clear_fmc_flags();
    fmc_lock();

    if (state != FMC_READY)
    {
        return DRV_FLASH_ERR_IO;
    }

    s_flash_info.erase_count++;
    return DRV_FLASH_OK;
}

/* 重扫两页刷新内部状态信息 */
static int flash_refresh_info(void)
{
    const uint8_t *a;
    const uint8_t *b;
    const uint8_t *latest;
    uint32_t records_a = 0U;
    uint32_t records_b = 0U;
    uint32_t errors_a = 0U;
    uint32_t errors_b = 0U;

    a = flash_scan_page(DRV_FLASH_PAGE_A_ADDR, &records_a, &errors_a);
    b = flash_scan_page(DRV_FLASH_PAGE_B_ADDR, &records_b, &errors_b);

    s_flash_info.page_a_records = records_a;
    s_flash_info.page_b_records = records_b;
    s_flash_info.crc_error_count = errors_a + errors_b;

    if (a == RT_NULL)
    {
        latest = b;
    }
    else if (b == RT_NULL)
    {
        latest = a;
    }
    else
    {
        latest = flash_seq_after(flash_rd32(b + 8U), flash_rd32(a + 8U)) ? b : a;
    }

    if (latest == RT_NULL)
    {
        s_flash_info.valid = 0U;
        s_flash_info.active_page = 0xFFU;
        s_flash_info.latest_seq = 0U;
        s_flash_info.param_count = 0U;
        return DRV_FLASH_EMPTY;
    }

    s_flash_info.valid = 1U;
    s_flash_info.active_page =
        (flash_page_of(latest) == DRV_FLASH_PAGE_A_ADDR) ? 0U : 1U;
    s_flash_info.latest_seq = flash_rd32(latest + 8U);
    s_flash_info.param_count = (uint16_t)(flash_rd16(latest + 6U) / DRV_FLASH_ENTRY_SIZE);

    return DRV_FLASH_OK;
}

/* 初始化内部实现（调用者需持有 s_flash_lock） */
static int flash_init_internal(void)
{
    rt_memset(&s_flash_info, 0, sizeof(s_flash_info));
    s_flash_info.active_page = 0xFFU;
    s_flash_info.last_error = DRV_FLASH_OK;

    s_flash_inited = RT_TRUE;

    return flash_refresh_info();
}

/* 初始化:清状态后扫描两页 */
int drv_flash_init(void)
{
    int ret;

    flash_lock_ensure();
    rt_mutex_take(&s_flash_lock, RT_WAITING_FOREVER);
    ret = flash_init_internal();
    rt_mutex_release(&s_flash_lock);

    return ret;
}

/* 读取参数:默认值铺底,再用 Flash 里的 TLV 覆盖 */
int drv_flash_load(drv_flash_params_t *params)
{
    const uint8_t *latest;
    const uint8_t *entry;
    uint16_t len;
    uint16_t i;
    param_id_t id;
    int ret;

    if (params == RT_NULL)
    {
        s_flash_info.last_error = DRV_FLASH_ERR_PARAM;
        return DRV_FLASH_ERR_PARAM;
    }

    flash_lock_ensure();
    rt_mutex_take(&s_flash_lock, RT_WAITING_FOREVER);

    /* 先铺默认值:记录里缺的 id 就保持默认,等于"加参数不影响老设置" */
    drv_param_fill_defaults(params->p, PARAM_NUM);

    if (!s_flash_inited)
    {
        ret = flash_init_internal();

        if ((ret != DRV_FLASH_OK) && (ret != DRV_FLASH_EMPTY))
        {
            rt_mutex_release(&s_flash_lock);
            return ret;
        }
    }

    latest = flash_find_latest(RT_NULL);

    if (latest == RT_NULL)
    {
        s_flash_info.last_error = DRV_FLASH_OK;
        rt_mutex_release(&s_flash_lock);
        return DRV_FLASH_EMPTY;
    }

    len = flash_payload_len(latest);

    for (i = 0U; i < (uint16_t)(len / DRV_FLASH_ENTRY_SIZE); i++)
    {
        entry = latest + FLASH_HEAD_SIZE + (i * DRV_FLASH_ENTRY_SIZE);
        id = (param_id_t)flash_rd16(entry);

        /* 未知 id(已删参数/新固件不认识的参数)直接跳过 */
        if ((id <= PARAM_ID_NONE) || (id > PARAM_ID_LAST))
        {
            continue;
        }

        /* 表里已删除的 id 也跳过 */
        if (drv_param_get(id) == RT_NULL)
        {
            continue;
        }

        params->p[(uint16_t)(id - 1)] =
            drv_param_clamp(id, (int32_t)(int16_t)flash_rd16(entry + 2U));
    }

    s_flash_info.last_error = DRV_FLASH_OK;
    rt_mutex_release(&s_flash_lock);

    return DRV_FLASH_OK;
}

/* 把 RAM 快照打包成 TLV 记录,返回实际占用字节数 */
static uint16_t flash_build_record(uint8_t *buf, uint32_t seq, const drv_flash_params_t *params)
{
    uint16_t count = 0U;
    uint16_t i;

    rt_memset(buf, 0xFF, DRV_FLASH_SLOT_SIZE);

    for (i = 0U; i < PARAM_NUM; i++)
    {
        if (drv_param_get((param_id_t)(i + 1U)) == RT_NULL)
        {
            continue;                                       /* 表里没有的 id 不落盘 */
        }

        flash_wr16(buf + FLASH_HEAD_SIZE + (count * DRV_FLASH_ENTRY_SIZE),
                   (uint16_t)(i + 1U));
        flash_wr16(buf + FLASH_HEAD_SIZE + (count * DRV_FLASH_ENTRY_SIZE) + 2U,
                   (uint16_t)params->p[i]);
        count++;
    }

    flash_wr32(buf, DRV_FLASH_MAGIC);
    flash_wr16(buf + 4U, DRV_FLASH_FORMAT);
    flash_wr16(buf + 6U, (uint16_t)(count * DRV_FLASH_ENTRY_SIZE));
    flash_wr32(buf + 8U, seq);

    flash_wr32(buf + FLASH_HEAD_SIZE + (count * DRV_FLASH_ENTRY_SIZE),
               flash_crc32(buf, (uint32_t)FLASH_HEAD_SIZE +
                                ((uint32_t)count * DRV_FLASH_ENTRY_SIZE)));

    return (uint16_t)(FLASH_HEAD_SIZE + (count * DRV_FLASH_ENTRY_SIZE) + 4U);
}

/* 保存内部实现:
 *   1. 与最新记录 payload 相同则跳过(减擦写);
 *   2. 活动页还有空槽则追加;
 *   3. 页满:擦备用页,把新记录写到备用页页首。
 *   A/B 页 ping-pong 保证擦除过程中断电也不丢上一份有效数据。 */
static int flash_save_internal(const drv_flash_params_t *params, rt_bool_t force)
{
    const uint8_t *latest;
    uint32_t active_page = DRV_FLASH_PAGE_A_ADDR;
    uint32_t standby_page;
    uint32_t slot;
    uint32_t seq;
    uint16_t used_len;
    int ret;

    if (params == RT_NULL)
    {
        s_flash_info.last_error = DRV_FLASH_ERR_PARAM;
        return DRV_FLASH_ERR_PARAM;
    }

    if (!s_flash_inited)
    {
        ret = flash_init_internal();

        if ((ret != DRV_FLASH_OK) && (ret != DRV_FLASH_EMPTY))
        {
            return ret;
        }
    }

    latest = flash_find_latest(&active_page);

    if (latest == RT_NULL)
    {
        active_page = DRV_FLASH_PAGE_A_ADDR;
        seq = 1U;
    }
    else
    {
        seq = flash_rd32(latest + 8U) + 1U;
    }

    standby_page = (active_page == DRV_FLASH_PAGE_A_ADDR)
                   ? DRV_FLASH_PAGE_B_ADDR
                   : DRV_FLASH_PAGE_A_ADDR;

    used_len = flash_build_record(s_flash_buf, seq, params);

    /* 值没变就不写,减少擦写次数 */
    if ((!force) && (latest != RT_NULL))
    {
        uint16_t latest_len = flash_payload_len(latest);

        if ((latest_len == flash_rd16(s_flash_buf + 6U)) &&
            (rt_memcmp(latest + FLASH_HEAD_SIZE,
                       s_flash_buf + FLASH_HEAD_SIZE,
                       latest_len) == 0))
        {
            s_flash_info.skip_count++;
            s_flash_info.last_error = DRV_FLASH_OK;
            return DRV_FLASH_OK;
        }
    }

    /* 优先在当前活动页追加 */
    slot = flash_blank_slot(active_page);

    if (slot != 0U)
    {
        ret = flash_program_record(slot, s_flash_buf, used_len);

        if (ret == DRV_FLASH_OK)
        {
            s_flash_info.last_error = DRV_FLASH_OK;
            (void)flash_refresh_info();
            return DRV_FLASH_OK;
        }
    }

    /* 擦备用页,把新记录写到备用页页首 */
    ret = flash_erase_page(standby_page);

    if (ret != DRV_FLASH_OK)
    {
        s_flash_info.last_error = ret;
        return ret;
    }

    ret = flash_program_record(standby_page, s_flash_buf, used_len);

    if (ret == DRV_FLASH_OK)
    {
        s_flash_info.last_error = DRV_FLASH_OK;
        (void)flash_refresh_info();
        return DRV_FLASH_OK;
    }

    s_flash_info.last_error = ret;
    return ret;
}

/* 保存参数(与最新记录完全相同则跳过) */
int drv_flash_save(const drv_flash_params_t *params)
{
    int ret;

    flash_lock_ensure();
    rt_mutex_take(&s_flash_lock, RT_WAITING_FOREVER);
    ret = flash_save_internal(params, RT_FALSE);
    rt_mutex_release(&s_flash_lock);

    return ret;
}

/* 强制保存参数(S2 恢复默认用,值相同也写一条) */
int drv_flash_save_force(const drv_flash_params_t *params)
{
    int ret;

    flash_lock_ensure();
    rt_mutex_take(&s_flash_lock, RT_WAITING_FOREVER);
    ret = flash_save_internal(params, RT_TRUE);
    rt_mutex_release(&s_flash_lock);

    return ret;
}

/* 获取诊断信息 */
const drv_flash_info_t *drv_flash_get_info(void)
{
    if (!s_flash_inited)
    {
        return RT_NULL;
    }

    return &s_flash_info;
}
