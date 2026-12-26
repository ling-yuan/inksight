/*
 * 产品入口。只启动运行时。
 * 面板、BLE、网络、刷新调度和串口诊断分别位于 app/、console/ 与 panel/。
 */
#include "app/app_runtime.h"

void app_main(void)
{
    app_runtime_start();
}
