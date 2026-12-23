#ifndef __APP_TYPES_H__
#define __APP_TYPES_H__

/* 机组模式 */
typedef enum
{
    APP_MODE_NONE = 0,      /* 未锁定（开机时 TSET == 水温） */
    APP_MODE_COOL,          /* 制冷：四通阀得电 */
    APP_MODE_HEAT           /* 制热：四通阀失电（默认位） */
} app_mode_t;

#endif /* __APP_TYPES_H__ */