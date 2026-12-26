#ifndef SERIAL_CONSOLE_H
#define SERIAL_CONSOLE_H

#include <stdbool.h>

/* 安装 UART0 与 USB Serial/JTAG，供诊断命令使用。 */
bool serial_console_install(void);
void serial_console_start(void);

#endif /* SERIAL_CONSOLE_H */
