#include "lcd.h"
#include "lcd_bsp.h"
#include "lcd_font.h"
#include <stddef.h>
#include <string.h>

static bool SetWindow(uint16_t x, uint16_t y, uint16_t width, uint16_t height)
{
    uint16_t start_x = x + LCD_COLUMN_OFFSET;
    uint16_t start_y = y + LCD_ROW_OFFSET;
    uint16_t end_x = start_x + width - 1U;
    uint16_t end_y = start_y + height - 1U;
    uint8_t columns[] = {start_x >> 8, start_x & 0xFFU, end_x >> 8, end_x & 0xFFU};
    uint8_t rows[] = {start_y >> 8, start_y & 0xFFU, end_y >> 8, end_y & 0xFFU};

    return LCD_BSP_WriteCommand(0x2A, columns, sizeof(columns)) &&
           LCD_BSP_WriteCommand(0x2B, rows, sizeof(rows)) &&
           LCD_BSP_WriteCommand(0x2C, NULL, 0);
}

bool LCD_Init(void)
{
    /* 初始化寄存器与伽马参数来自达妙 CtrBoard-H7_LCD/User/lcd.c。 */
    static const struct {
        uint8_t command;
        uint8_t length;
        uint8_t data[14];
    } sequence[] = {
        {0x36, 1, {LCD_MADCTL}},
        {0x3A, 1, {0x05}},
        {0xB2, 5, {0x0C, 0x0C, 0x00, 0x33, 0x33}},
        {0xB7, 1, {0x35}},
        {0xBB, 1, {0x32}},
        {0xC2, 1, {0x01}},
        {0xC3, 1, {0x15}},
        {0xC4, 1, {0x20}},
        {0xC6, 1, {0x0F}},
        {0xD0, 2, {0xA4, 0xA1}},
        {0xE0, 14, {0xD0, 0x08, 0x0E, 0x09, 0x09, 0x05, 0x31,
                     0x33, 0x48, 0x17, 0x14, 0x15, 0x31, 0x34}},
        {0xE1, 14, {0xD0, 0x08, 0x0E, 0x09, 0x09, 0x15, 0x31,
                     0x33, 0x48, 0x17, 0x14, 0x15, 0x31, 0x34}},
        {0x21, 0, {0}},
        {0x29, 0, {0}}
    };

    LCD_BSP_Reset();
    LCD_BSP_DelayMs(100);
    if (!LCD_BSP_WriteCommand(0x11, NULL, 0)) {
        return false;
    }
    LCD_BSP_DelayMs(120);
    for (size_t i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++) {
        if (!LCD_BSP_WriteCommand(sequence[i].command, sequence[i].data, sequence[i].length)) {
            return false;
        }
    }
    return true;
}

bool LCD_FillRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint16_t color)
{
    if (width == 0U || height == 0U || x >= LCD_WIDTH || y >= LCD_HEIGHT ||
        width > LCD_WIDTH - x || height > LCD_HEIGHT - y) {
        return false;
    }
    if (!SetWindow(x, y, width, height)) {
        return false;
    }

    uint8_t pixels[LCD_WIDTH * 2U];
    for (uint16_t column = 0; column < width; column++) {
        pixels[column * 2U] = color >> 8;
        pixels[column * 2U + 1U] = color & 0xFFU;
    }
    for (uint16_t row = 0; row < height; row++) {
        if (!LCD_BSP_WriteData(pixels, width * 2U)) {
            return false;
        }
        /* 每行主动阻塞一次，同为 Low 的接收任务也能获得运行时间。 */
        LCD_BSP_DelayMs(1);
    }
    return true;
}

bool LCD_DrawString(uint16_t x, uint16_t y, const char *text,
                    uint16_t foreground, uint16_t background)
{
    if (text == NULL || x >= LCD_WIDTH || y > LCD_HEIGHT - 16U) {
        return false;
    }
    size_t length = strlen(text);
    if (length == 0U || length > (LCD_WIDTH - x) / 8U) {
        return false;
    }
    if (!SetWindow(x, y, length * 8U, 16)) {
        return false;
    }

    uint8_t pixels[LCD_WIDTH * 2U];
    for (uint16_t row = 0; row < 16U; row++) {
        for (size_t character = 0; character < length; character++) {
            uint8_t code = (uint8_t)text[character];
            if (code < 32U || code > 126U) {
                code = '?';
            }
            uint8_t bits = lcd_font_8x16[code - 32U][row];
            for (uint16_t column = 0; column < 8U; column++) {
                uint16_t color = (bits & (1U << column)) ? foreground : background;
                size_t offset = (character * 8U + column) * 2U;
                pixels[offset] = color >> 8;
                pixels[offset + 1U] = color & 0xFFU;
            }
        }
        if (!LCD_BSP_WriteData(pixels, length * 16U)) {
            return false;
        }
        LCD_BSP_DelayMs(1);
    }
    return true;
}
