#include <stdio.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>



//添加头文件
#include "mb_slave.h"

int main(void)
{
    mb_slave_init();


    return RT_EOK;
}
