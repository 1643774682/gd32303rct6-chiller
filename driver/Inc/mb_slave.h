#ifndef __MB_SLAVE_H__
#define __MB_SLAVE_H__

#include <rtthread.h>
#include "drv_param.h"

/* ======================= 从机与串口配置 ======================= */
#define MB_SLAVE_ADDR           1       //本机从机地址
#define MB_UART_NAME            "uart3" //485 串口
#define MB_UART_BAUDRATE        9600    //波特率
#define MB_FRAME_TIMEOUT_TICK   20      //帧内字符间空闲判定(20ms)

/* ======================= 保持寄存器地址表 ======================= */
/* 完整迁移裸机 driver_modbus.h 的三段式地址布局 */
#define REG_STATUS_START        0x0000U
#define REG_STATUS_END          0x000BU /* C00~C11 共 12 个状态寄存器 */

#define REG_CMD_START           0x0064U
#define REG_CMD_END             0x0069U
#define REG_CMD_S0_POWER        0x0064U /* 0=停止,非 0=启动 */
#define REG_CMD_S1_SET_TEMP     0x0065U /* 设定温度,单位 0.1℃ */
#define REG_CMD_S2_OUTPUTS      0x0066U /* 输出控制 bit0=臭氧,其余保留 */
#define REG_CMD_S3_PUMP_SPEED   0x0067U /* 水泵转速 0~100%,写0停泵 */
#define REG_CMD_S4_REBOOT       0x0068U /* 写 1 重启冷水机 */
#define REG_CMD_S5_FACTORY      0x0069U /* 写 1 恢复默认参数 */

#define REG_PARAM_START         0x00C8U /* P01 起始地址 200 */
#define REG_PARAM_END           0x00EBU /* P35 结束地址 235（209 为空地址） */
#define REG_REG_AREA_END        0x00FFU /* holding_reg 最大下标 255 */

#define MB_REG_COUNT            256U
#define MB_MAX_REG_PER_FRAME    50U     /* 与裸机一致：单帧最多读写 50 个寄存器 */
#define MB_EXC_WRITE_FAIL       6       /* 与裸机 MODBUS_EXC_WRITE_FAIL 对齐 */

/* ======================= 诊断信息 ======================= */
typedef struct
{
    rt_uint32_t rx_frame_count;         /* 收到的完整 RTU 帧数量 */
    rt_uint32_t tx_response_count;      /* 成功发送的响应帧数量 */
    rt_uint32_t rx_crc_error_count;     /* CRC/帧格式错误数量 */
    rt_uint32_t rx_func_error_count;    /* 非法功能码次数 */
    rt_uint32_t rx_addr_error_count;    /* 非法地址/数量次数 */
    rt_uint32_t rx_param_error_count;   /* 参数值非法次数 */
    rt_int32_t  last_result;            /* 最近一次协议栈处理结果 */
    rt_uint8_t  last_function;          /* 最近一次功能码 */
    rt_uint32_t last_addr;              /* 最近一次访问地址 */
    rt_uint32_t last_value;             /* 最近一次写入值 */
} mb_diag_t;

/* 命令区写回调：由 Modbus 线程在持有寄存器锁时调用，只允许做
 * 非阻塞投递（如 rt_mb_send/rt_event_send），禁止阻塞或反向调用业务。 */
typedef void (*mb_write_hook_t)(rt_uint16_t addr, rt_uint16_t value);

/* ======================= 接口 ======================= */
int mb_slave_init(void);

/* 应用层写保持寄存器 */
int mb_slave_set_status(rt_uint16_t addr, rt_uint16_t value);
int mb_slave_set_status_block(rt_uint16_t start_addr,
                              const rt_uint16_t *values, rt_uint16_t num);
int mb_slave_set_block(rt_uint16_t start_addr,
                       const rt_uint16_t *values, rt_uint16_t num);

/* 应用层读保持寄存器 / 命令区 */
int mb_slave_get_reg(rt_uint16_t addr, rt_uint16_t *value);
int mb_slave_get_cmd(rt_uint16_t addr, rt_uint16_t *value);

/* 原子取走并清零命令：返回 0=成功取到非零命令；1=命令为 0；-1=地址非法 */
int mb_slave_take_cmd(rt_uint16_t addr, rt_uint16_t *value);
int mb_slave_clear_cmd(rt_uint16_t addr);

/* 命令区写通知钩子（线程安全，只保存指针） */
void mb_slave_set_write_hook(mb_write_hook_t hook);

/* 当前 Modbus 线程是否正在处理/发送一帧，用于 S4 复位前等应答发完 */
rt_bool_t mb_slave_is_tx_busy(void);

/* 诊断信息拷贝 */
int mb_slave_get_diag(mb_diag_t *out);

#endif /* __MB_SLAVE_H__ */