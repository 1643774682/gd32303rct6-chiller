#include "drv_param.h"

/* 参数总表:P01~P36 的 min/max/def/scale/type,迁移自原工程 driver_param.c */
static const param_def_t s_param_def[] =
{
    { PARAM_ID_P01, 200U,     1,    20,    10, 1, PARAM_TYPE_U16 },         //P01 温度控制回差 1~20,默认10(1.0℃)
    { PARAM_ID_P02, 201U,     0,   350,    50, 1, PARAM_TYPE_U16 },         //P02 水流低阈值 0~350,默认50(5.0L/min)
    { PARAM_ID_P03, 202U,   300,   700,   700, 1, PARAM_TYPE_U16 },         //P03 环境高保护 300~700,默认700(70.0℃)
    { PARAM_ID_P04, 203U,   -90,   150,     0, 1, PARAM_TYPE_I16 },         //P04 环境低保护 -90~150,默认0(0.0℃)
    { PARAM_ID_P05, 204U,   460,   550,   500, 1, PARAM_TYPE_U16 },         //P05 水温高保护 460~550,默认500(50.0℃)
    { PARAM_ID_P06, 205U,   -30,    50,   -30, 1, PARAM_TYPE_I16 },         //P06 水温低保护 -30~50,默认-30(-3.0℃)
    { PARAM_ID_P07, 206U,   600,  1500,  1200, 1, PARAM_TYPE_U16 },         //P07 排气高保护 600~1500,默认1200(120.0℃)
    { PARAM_ID_P08, 207U,   250,   430,   400, 1, PARAM_TYPE_U16 },         //P08 设定温度上限 250~430,默认400(40.0℃)
    { PARAM_ID_P09, 208U,     0,   100,    10, 1, PARAM_TYPE_U16 },         //P09 设定温度下限 0~100,默认10(1.0℃)
    { PARAM_ID_P10, 209U,     0,   100,    50, 0, PARAM_TYPE_U16 },         //P10 水泵调速 0~100,默认50(%)
    { PARAM_ID_P11, 210U,     0,   100,    50, 0, PARAM_TYPE_U16 },         //P11 DC风机调速 0~100,默认50(%)
    { PARAM_ID_P12, 211U,  -100,   100,     0, 1, PARAM_TYPE_I16 },         //P12 水温温度补偿 -100~100,默认0(0.0℃)
    { PARAM_ID_P13, 212U,     0,     1,     1, 0, PARAM_TYPE_U16 },         //P13 EEV模式 0=手动 1=自动,默认1
    { PARAM_ID_P14, 213U,     0,  4800,  2000, 1, PARAM_TYPE_U16 },         //P14 EEV手动开度 0~4800,默认2000(200.0P)
    { PARAM_ID_P15, 214U,   400,  2500,   800, 1, PARAM_TYPE_U16 },         //P15 EEV最小开度 400~2500,默认800(80.0P)
    { PARAM_ID_P16, 215U,    10,   100,    50, 1, PARAM_TYPE_U16 },         //P16 EEV过热度比例系数 KP 10~100,默认50(5.0)
    { PARAM_ID_P17, 216U,    10,   100,    20, 1, PARAM_TYPE_U16 },         //P17 EEV过热度微分系数 KD 10~100,默认20(2.0)
    { PARAM_ID_P18, 217U,   100,  2400,   450, 1, PARAM_TYPE_U16 },         //P18 EEV调节周期 100~2400,默认450(45.0s)
    { PARAM_ID_P19, 218U,  -100,   100,    20, 1, PARAM_TYPE_I16 },         //P19 制热目标过热度 阀前<=20℃,默认20(2.0℃)
    { PARAM_ID_P20, 219U,  -100,   100,    30, 1, PARAM_TYPE_I16 },         //P20 制热目标过热度 20<阀前<=30℃,默认30(3.0℃)
    { PARAM_ID_P21, 220U,  -100,   100,    20, 1, PARAM_TYPE_I16 },         //P21 制热目标过热度 30<阀前<=40℃,默认20(2.0℃)
    { PARAM_ID_P22, 221U,  -100,   100,    10, 1, PARAM_TYPE_I16 },         //P22 制热目标过热度 阀前>40℃,默认10(1.0℃)
    { PARAM_ID_P23, 222U,  -100,   100,    10, 1, PARAM_TYPE_I16 },         //P23 制冷目标过热度 阀后<=5℃,默认10(1.0℃)
    { PARAM_ID_P24, 223U,  -100,   100,    10, 1, PARAM_TYPE_I16 },         //P24 制冷目标过热度 5<阀后<=10℃,默认10(1.0℃)
    { PARAM_ID_P25, 224U,  -100,   100,    10, 1, PARAM_TYPE_I16 },         //P25 制冷目标过热度 10<阀后<=20℃,默认10(1.0℃)
    { PARAM_ID_P26, 225U,  -100,   100,    10, 1, PARAM_TYPE_I16 },         //P26 制冷目标过热度 阀后>20℃,默认10(1.0℃)
    { PARAM_ID_P27, 226U,   700,  1100,   950, 1, PARAM_TYPE_U16 },         //P27 EEV最大排气温度 700~1100,默认950(95.0℃);排气>=P27 主阀强制开到480P
    { PARAM_ID_P28, 227U,     0,   200,    30, 1, PARAM_TYPE_U16 },         //P28 主阀恢复回差 0~200,默认30(3.0℃);排气<P27-3×P28 才恢复过热度闭环
    { PARAM_ID_P29, 228U,    10,  1200,   450, 1, PARAM_TYPE_U16 },         //P29 累计制热运行时间设定值 10~1200,默认450(45.0min)
    { PARAM_ID_P30, 229U,    10,   250,    80, 1, PARAM_TYPE_U16 },         //P30 化霜最长运行时间 10~250,默认80(8.0min)
    { PARAM_ID_P31, 230U,    10,   250,   120, 1, PARAM_TYPE_U16 },         //P31 退出化霜阀前温度 10~250,默认120(12.0℃)
    { PARAM_ID_P32, 231U,  -200,   200,   -70, 1, PARAM_TYPE_I16 },         //P32 进入化霜阀前温度 -200~200,默认-70(-7.0℃)
    { PARAM_ID_P33, 232U,     0,   150,    90, 1, PARAM_TYPE_U16 },         //P33 进入化霜(环温-阀前)温差 0~150,默认90(9.0℃)
    { PARAM_ID_P34, 233U,     0,   200,   150, 1, PARAM_TYPE_U16 },         //P34 可进入化霜室外环境温度 0~200,默认150(15.0℃)
    { PARAM_ID_P35, 234U,  -200,   200,    20, 1, PARAM_TYPE_I16 },         //P35 制热退出化霜出水温度 -200~200,默认20(2.0℃)
    { PARAM_ID_P36, 235U,     0,  4800,  4800, 1, PARAM_TYPE_U16 },         //P36 化霜EEV主阀开度 0~4800,默认4800(480.0P)
};

//计算表长度
#define PARAM_DEF_COUNT     (sizeof(s_param_def) / sizeof(s_param_def[0]))

//表里不能为空,也不能超过 id 数组上限
typedef char param_def_count_check[(PARAM_DEF_COUNT > 0U) ? 1 : -1];
typedef char param_def_id_check[((PARAM_DEF_COUNT + 1U) <= PARAM_ID_MAX) ? 1 : -1];

//按 id 查定义
const param_def_t *drv_param_get(param_id_t id)
{
    uint16_t i;

    if ((id <= PARAM_ID_NONE) || (id >= PARAM_ID_MAX))
    {
        return RT_NULL;
    }

    for (i = 0U; i < PARAM_DEF_COUNT; i++)
    {
        if (s_param_def[i].id == (uint16_t)id)
        {
            if (s_param_def[i].addr == PARAM_ADDR_NONE)                      //参数已删除
            {
                return RT_NULL;
            }

            return &s_param_def[i];
        }
    }

    return RT_NULL;
}

//按地址查 id
param_id_t drv_param_id_by_addr(uint16_t addr)
{
    uint16_t i;

    for (i = 0U; i < PARAM_DEF_COUNT; i++)
    {
        if ((s_param_def[i].addr == addr) && (addr != PARAM_ADDR_NONE))
        {
            return (param_id_t)s_param_def[i].id;
        }
    }

    return PARAM_ID_NONE;
}

//地址是否有效
rt_bool_t drv_param_addr_valid(uint16_t addr)
{
    return (drv_param_id_by_addr(addr) != PARAM_ID_NONE) ? RT_TRUE : RT_FALSE;
}

//值是否在范围内
rt_bool_t drv_param_value_ok(uint16_t addr, int16_t value)
{
    const param_def_t *def = drv_param_get(drv_param_id_by_addr(addr));

    if (def == RT_NULL)
    {
        return RT_TRUE;                                                     //不是参数地址,不在这里判
    }

    if (value < def->min)
    {
        return RT_FALSE;
    }

    if (value > def->max)
    {
        return RT_FALSE;
    }

    return RT_TRUE;
}

//取默认值
int16_t drv_param_default(param_id_t id)
{
    const param_def_t *def = drv_param_get(id);

    return (def != RT_NULL) ? def->def : 0;
}

//夹到允许范围
int16_t drv_param_clamp(param_id_t id, int32_t value)
{
    const param_def_t *def = drv_param_get(id);

    if (def == RT_NULL)
    {
        return (int16_t)value;
    }

    if (value < (int32_t)def->min)
    {
        return def->min;
    }

    if (value > (int32_t)def->max)
    {
        return def->max;
    }

    return (int16_t)value;
}

//整表填默认值
void drv_param_fill_defaults(int16_t *values, uint16_t num)
{
    uint16_t i;

    if (values == RT_NULL)
    {
        return;
    }

    if (num > PARAM_NUM)
    {
        num = PARAM_NUM;
    }

    for (i = 0U; i < num; i++)
    {
        values[i] = 0;                                                      //先清 0,覆盖"表里没有的 id"
    }

    for (i = 0U; i < PARAM_DEF_COUNT; i++)
    {
        uint16_t idx = (uint16_t)(s_param_def[i].id - 1U);

        if ((s_param_def[i].addr != PARAM_ADDR_NONE) && (idx < num))
        {
            values[idx] = s_param_def[i].def;
        }
    }
}

//有效参数条数
uint16_t drv_param_count(void)
{
    uint16_t i;
    uint16_t count = 0U;

    for (i = 0U; i < PARAM_DEF_COUNT; i++)
    {
        if (s_param_def[i].addr != PARAM_ADDR_NONE)
        {
            count++;
        }
    }

    return count;
}
