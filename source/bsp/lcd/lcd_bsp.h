#ifndef LCD_BSP_H
#define LCD_BSP_H

#include <stdbool.h>
#include <stdint.h>

/* 由已启动调度器的 LCD 任务调用，SPI1 由该任务独占。 */
void LCD_BSP_Reset(void);
void LCD_BSP_SetBacklight(bool enabled);
void LCD_BSP_DelayMs(uint32_t milliseconds);
bool LCD_BSP_WriteCommand(uint8_t command, const uint8_t *data, uint16_t length);
bool LCD_BSP_WriteData(const uint8_t *data, uint16_t length);

#endif
