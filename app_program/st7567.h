#ifndef ST7567_H_
#define ST7567_H_

#include <tk/tkernel.h>

#define ST7567_LCD_WIDTH    128
#define ST7567_LCD_HEIGHT   32
#define ST7567_LCD_PAGES    (ST7567_LCD_HEIGHT / 8)

#define ST7567_PIN_SDA      14
#define ST7567_PIN_SCL      15

ER   st7567_init(void);
void st7567_clear(void);
void st7567_cursor(UB row, UB col);
void st7567_print(const char *str);
void st7567_update(void);

#endif /* ST7567_H_ */
