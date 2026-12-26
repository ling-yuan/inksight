/*
 * 本板引脚。屏幕控制器与参考工程相同，走线不同。
 * 禁止把参考工程 DIN=3 CS=5 DC=6 RST=7 抄到本板。
 */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#define PIN_EPD_DIN          6   /* MOSI，读寄存器时兼作双向 SDA */
#define PIN_EPD_SCK          4
#define PIN_EPD_CS           7
#define PIN_EPD_DC           1
#define PIN_EPD_RST          2
#define PIN_EPD_BUSY         10  /* JD79665 BUSY_N：0=忙，1=闲 */

#endif /* BOARD_CONFIG_H */
