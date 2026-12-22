#ifndef __MB_SLAVE_H__
#define __MB_SLAVE_H__

#include <rtthread.h>
#include <string.h>

/* Modbus RTU 从机参数 */
#define MB_SLAVE_ADDR           1       /* 本机从机地址 */
#define MB_UART_NAME            "uart3" /* 485 挂的串口 PC10 TX / PC11 RX */
#define MB_UART_BAUDRATE        9600
#define MB_FRAME_TIMEOUT_TICK   20      /* 帧内字符间空闲判定 20tick=20ms */

/* 初始化入口:main.c 调用一次 */
int mb_slave_init(void);

#endif /* __MB_SLAVE_H__ */
