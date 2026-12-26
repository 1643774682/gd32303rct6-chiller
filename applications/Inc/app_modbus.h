#ifndef __APP_MODBUS_H__
#define __APP_MODBUS_H__

#include <stdint.h>
#include <stdbool.h>

/* 应用层 Modbus 桥（新协议）
 * - ipc_init：初始化命令邮箱 + 注册 mb_slave 写钩子（必须在 mb_slave_init 前调用）
 * - init：把 P01~P35（200~235，209空）和 S0~S5 初值推到 holding_reg，主机上电即可读
 * - handle_cmds：从邮箱取出命令写事件，立即处理 S0~S5
 * - poll：10ms 兜底处理 S0~S5 + 参数区写入同步 + 100ms 刷新状态区
 * - refresh_status：刷新 C00~C11
 *
 * RT 版本把裸机 Driver_modbus_get_cmd/take_cmd 的轮询接收，升级为：
 *   mb_slave 写命令区 → 钩子 → rt_mailbox + rt_event 唤醒工作线程处理；
 *   10ms poll 仍保留同值比较/寄存器件兜底，保证邮箱满或事件丢失时不丢命令。 */
void app_modbus_ipc_init(void);
void app_modbus_init(void);
void app_modbus_handle_cmds(void);
void app_modbus_poll(void);
void app_modbus_refresh_status(void);

#endif /* __APP_MODBUS_H__ */