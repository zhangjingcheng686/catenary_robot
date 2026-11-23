#ifndef LCD_H
#define LCD_H

#include <stdbool.h>
#include <stdint.h>

/* 对应官方 USE_HORIZONTAL=0：按键朝下竖屏，行地址偏移 20。
 * 若实机安装方向恰好上下相反，将 MADCTL 改为 0xC0U 即可翻转180度。 */
#define LCD_WIDTH          240U
#define LCD_HEIGHT         280U
#define LCD_MADCTL         0x00U
#define LCD_COLUMN_OFFSET  0U
#define LCD_ROW_OFFSET     20U
#define LCD_BLACK   0x0000U
#define LCD_WHITE   0xFFFFU
#define LCD_RED     0xF800U
#define LCD_GREEN   0x07E0U
#define LCD_BLUE    0x001FU
#define LCD_CYAN    0x07FFU
#define LCD_YELLOW  0xFFE0U
#define LCD_GRAY    0x8410U

bool LCD_Init(void);
bool LCD_FillRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint16_t color);
/* ASCII 8x16 字体，坐标是文字左上角，文字逐行传输。 */
bool LCD_DrawString(uint16_t x, uint16_t y, const char *text,
                    uint16_t foreground, uint16_t background);

#endif
