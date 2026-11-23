#ifndef LCD_DISPLAY_H
#define LCD_DISPLAY_H

#include <stdint.h>

typedef enum {
    LCD_DISPLAY_NOT_STARTED = 0,
    LCD_DISPLAY_INITIALIZING = 1,
    LCD_DISPLAY_DRAWING = 2,
    LCD_DISPLAY_PAGE_SENT = 3,
    LCD_DISPLAY_TRANSFER_FAILED = 4
} LCDDisplayStage_t;

typedef struct {
    LCDDisplayStage_t stage;
    uint32_t init_attempts;
    uint32_t refresh_count;
    uint32_t spi_failures;
    uint32_t rows_redrawn;
    uint32_t last_refresh_ms;
    uint32_t max_refresh_ms;
    uint32_t stack_free_bytes;
} LCDDisplayDebug_t;

/* 只供调试观察；PAGE_SENT 表示 MCU 发送完成，不代表屏幕回读确认。 */
extern volatile LCDDisplayDebug_t lcd_display_debug;

void LCDDisplay_Task(void *argument);

#endif
