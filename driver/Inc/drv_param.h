#ifndef __DRV_PARAM_H__
#define __DRV_PARAM_H__

#include <rtthread.h>

//200~255 都给参数区
#define PARAM_ADDR_NONE             (0xFFFFU)                               //该id已删除
#define PARAM_ADDR_START            (200U)                                  //P01 起始地址
#define PARAM_ADDR_END              (255U)                                  //参数区末尾

typedef enum
{
    PARAM_ID_NONE = 0,                                                      //无效 id

    PARAM_ID_P01  = 1,                                                      //温度控制回差
    PARAM_ID_P02  = 2,                                                      //水流低阈值
    PARAM_ID_P03  = 3,                                                      //环境高保护
    PARAM_ID_P04  = 4,                                                      //环境低保护
    PARAM_ID_P05  = 5,                                                      //水温高保护
    PARAM_ID_P06  = 6,                                                      //水温低保护
    PARAM_ID_P07  = 7,                                                      //排气高保护
    PARAM_ID_P08  = 8,                                                      //设定温度上限
    PARAM_ID_P09  = 9,                                                      //设定温度下限
    PARAM_ID_P10  = 10,                                                     //水泵调速
    PARAM_ID_P11  = 11,                                                     //DC风机调速
    PARAM_ID_P12  = 12,                                                     //水温温度补偿
    PARAM_ID_P13  = 13,                                                     //EEV模式 0=手动 1=自动
    PARAM_ID_P14  = 14,                                                     //EEV手动开度
    PARAM_ID_P15  = 15,                                                     //EEV最小开度
    PARAM_ID_P16  = 16,                                                     //EEV过热度比例系数 KP
    PARAM_ID_P17  = 17,                                                     //EEV过热度微分系数 KD
    PARAM_ID_P18  = 18,                                                     //EEV调节周期
    PARAM_ID_P19  = 19,                                                     //制热目标过热度 阀前<=20℃
    PARAM_ID_P20  = 20,                                                     //制热目标过热度 20<阀前<=30℃
    PARAM_ID_P21  = 21,                                                     //制热目标过热度 30<阀前<=40℃
    PARAM_ID_P22  = 22,                                                     //制热目标过热度 阀前>40℃
    PARAM_ID_P23  = 23,                                                     //制冷目标过热度 阀后<=5℃
    PARAM_ID_P24  = 24,                                                     //制冷目标过热度 5<阀后<=10℃
    PARAM_ID_P25  = 25,                                                     //制冷目标过热度 10<阀后<=20℃
    PARAM_ID_P26  = 26,                                                     //制冷目标过热度 阀后>20℃
    PARAM_ID_P27  = 27,                                                     //EEV最大排气温度(强制开大点)
    PARAM_ID_P28  = 28,                                                     //主阀恢复正常控制温度回差
    PARAM_ID_P29  = 29,                                                     //累计制热运行时间设定值
    PARAM_ID_P30  = 30,                                                     //化霜运行设定最长化霜时间
    PARAM_ID_P31  = 31,                                                     //退出化霜阀前温度
    PARAM_ID_P32  = 32,                                                     //进入化霜阀前温度
    PARAM_ID_P33  = 33,                                                     //进入化霜环境温度与阀前温度差
    PARAM_ID_P34  = 34,                                                     //可进入化霜室外环境温度
    PARAM_ID_P35  = 35,                                                     //制热退出化霜的出水温度条件
    PARAM_ID_P36  = 36,                                                     //化霜EEV主阀开度

    PARAM_ID_MAX  = 64                                                      //id 数组上限,不是参数个数
} param_id_t;

/* 加参数时只改这一行 */
#define PARAM_ID_LAST               (PARAM_ID_P36)

//参数个数
#define PARAM_NUM                   (PARAM_ID_LAST)

//数据类型
typedef enum
{
    PARAM_TYPE_U16 = 0,                                                     //无符号
    PARAM_TYPE_I16 = 1                                                      //有符号(负温度、负补偿)
} param_type_t;

//单条参数定义
typedef struct
{
    uint16_t    id;                                                         //参数 id,param_id_t
    uint16_t    addr;                                                       //当前 Modbus 地址,PARAM_ADDR_NONE=已删除
    int16_t     min;                                                        //允许最小值(原始值)
    int16_t     max;                                                        //允许最大值(原始值)
    int16_t     def;                                                        //默认值(原始值)
    uint8_t     scale;                                                      //精度:0=×1,1=×0.1,2=×0.01
    uint8_t     type;                                                       //param_type_t
} param_def_t;

/* 查表:按 id 取定义,未定义/已删除返回 RT_NULL */
const param_def_t *drv_param_get(param_id_t id);

/* 查表:按 Modbus 地址取 id,没定义返回 PARAM_ID_NONE */
param_id_t drv_param_id_by_addr(uint16_t addr);

/* 地址是否落在参数表里 */
rt_bool_t drv_param_addr_valid(uint16_t addr);

/* 值是否在该地址允许的范围内;非参数地址一律返回 RT_TRUE(不归这里管) */
rt_bool_t drv_param_value_ok(uint16_t addr, int16_t value);

/* 按 id 取默认值,未定义返回 0 */
int16_t drv_param_default(param_id_t id);

/* 按 id 把任意值夹到 [min,max],未定义原样返回 */
int16_t drv_param_clamp(param_id_t id, int32_t value);

/* 把 num 个参数(按 id-1 下标)全部填成默认值,未定义的 id 填 0 */
void drv_param_fill_defaults(int16_t *values, uint16_t num);

/* 当前表里有效参数的条数(调试/自检用) */
uint16_t drv_param_count(void);

#endif /* __DRV_PARAM_H__ */
