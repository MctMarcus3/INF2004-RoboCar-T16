#ifndef SH1106_H_
#define SH1106_H_

#include "buddy4_kernel.h"

#define SH1106_LCD_WIDTH 128
#define SH1106_LCD_HEIGHT 64
#define SH1106_LCD_PAGES (SH1106_LCD_HEIGHT / 8) /* 8 Pages (0-7) */

/* 132-column internal RAM: visible 128 columns start at offset 2 */
#define SH1106_COL_OFFSET 2

/* Standard I2C 7-bit address for 1.3" OLEDs */
#define SH1106_I2C_ADDR 0x3C

#define SH1106_PIN_SDA 14
#define SH1106_PIN_SCL 15

ER sh1106_init(void);
void sh1106_clear(void);
void sh1106_cursor(UB row, UB col);
void sh1106_print(const char *str);
void sh1106_update(void);

#endif /* SH1106_H_ */
