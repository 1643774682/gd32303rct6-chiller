#ifndef __MB_SLAVE_H__
#define __MB_SLAVE_H__

#include <rtthread.h>
#include <string.h>


#define MB_SLAVE_ADDR           1       //本机从机地址
#define MB_UART_NAME            "uart3" //485串口
#define MB_UART_BAUDRATE        9600    //波特率
#define MB_FRAME_TIMEOUT_TICK   20      //帧内字符间空闲判定

//初始化
int mb_slave_init(void);

#endif /* __MB_SLAVE_H__ */
