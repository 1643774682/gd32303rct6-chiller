#include <stdio.h>
#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

#include "app_task.h"

int main(void)
{
    /* 全部驱动 + 业务逻辑在 app_task_init 里按启动顺序初始化，
     * 最后启动应用工作线程和 10ms/1s 软定时器。 */
    app_task_init();

    return RT_EOK;
}