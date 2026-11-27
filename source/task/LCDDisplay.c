#include "LCDDisplay.h"
#include "lcd.h"
#include "lcd_bsp.h"
#include "lcd_status.h"
#include "MotorFeedback.h"
#include "MotorControl.h"
#include "HostComm.h"
#include "main.h"
#include "cmsis_os2.h"
#include "log.h"
#include <string.h>

volatile LCDDisplayDebug_t lcd_display_debug = {0};

/* 只有 LCD 任务使用，放在静态区，避免页面缓存挤占任务栈。 */
static LCDStatusPage_t page;
static LCDStatusPage_t displayed;
static uint8_t row_valid[LCD_STATUS_ROWS];
static MotorFeedback_t feedback;
static RobotControlStatus_t control;
static bool have_feedback;
static bool have_control;

static bool DrawChangedRow(unsigned int row)
{
    unsigned int first = 0;
    unsigned int end = LCD_STATUS_COLUMNS;
    if (row_valid[row] && displayed.color[row] == page.color[row]) {
        while (first < end && displayed.text[row][first] == page.text[row][first]) {
            first++;
        }
        if (first == end) {
            return true;
        }
        while (end > first && displayed.text[row][end - 1U] == page.text[row][end - 1U]) {
            end--;
        }
    }
    char changed[LCD_STATUS_COLUMNS + 1U];
    memcpy(changed, &page.text[row][first], end - first);
    changed[end - first] = '\0';
    if (!LCD_DrawString(first * 8U, LCDStatus_RowY(row), changed, page.color[row], LCD_BLACK)) {
        return false;
    }
    memcpy(displayed.text[row], page.text[row], sizeof(page.text[row]));
    displayed.color[row] = page.color[row];
    row_valid[row] = 1;
    lcd_display_debug.rows_redrawn++;
    return true;
}

static bool RefreshPage(void)
{
    /* Peek 让 MotorControl、HostComm 和 LCD 共用一份反馈。 */
    if (MotorFeedback_GetLatest(&feedback)) {
        have_feedback = true;
    }
    if (MotorControl_GetStatus(&control)) {
        have_control = true;
    }
    /* 在读取之后取时间，避免任务被抢占时新快照时间晚于 now。 */
    LCDStatus_BuildPage(have_feedback ? &feedback : NULL,
                        have_control ? &control : NULL, HostComm_IsOnline(), HAL_GetTick(), &page);
    lcd_display_debug.rows_redrawn = 0;
    static const uint8_t order[LCD_STATUS_ROWS] = {
        LCD_STATUS_HEADER_ROW, LCD_STATUS_TABLE_ROW,
        2, 3, 4, 5, 6, 7, 8, 9, 10
    };
    for (unsigned int i = 0; i < LCD_STATUS_ROWS; i++) {
        if (!DrawChangedRow(order[i])) {
            return false;
        }
    }
    return true;
}

void LCDDisplay_Task(void *argument)
{
    (void)argument;
    LCD_BSP_SetBacklight(true);
    for (;;) {
        lcd_display_debug.init_attempts++;
        lcd_display_debug.stage = LCD_DISPLAY_INITIALIZING;
        memset(row_valid, 0, sizeof(row_valid));
        bool ready = LCD_Init();
        if (ready) {
            lcd_display_debug.stage = LCD_DISPLAY_DRAWING;
            ready = LCD_FillRect(0, 0, LCD_WIDTH, LCD_HEIGHT, LCD_BLACK);
            if (ready) {
                ready = LCD_FillRect(LCD_STATUS_DIVIDER_X, LCD_STATUS_DIVIDER_Y,
                                     LCD_STATUS_DIVIDER_WIDTH, 1, LCD_GRAY);
            }
        }
        while (ready) {
            uint32_t started = HAL_GetTick();
            lcd_display_debug.stage = LCD_DISPLAY_DRAWING;
            ready = RefreshPage();
            if (!ready) {
                break;
            }
            uint32_t elapsed = HAL_GetTick() - started;
            lcd_display_debug.last_refresh_ms = elapsed;
            if (elapsed > lcd_display_debug.max_refresh_ms) {
                lcd_display_debug.max_refresh_ms = elapsed;
            }
            lcd_display_debug.refresh_count++;
            lcd_display_debug.stack_free_bytes = osThreadGetStackSpace(osThreadGetId());
            lcd_display_debug.stage = LCD_DISPLAY_PAGE_SENT;
            /* 不追赶错过的刷新周期；绘制过慢时至少阻塞一次。 */
            LCD_BSP_DelayMs(elapsed < LCD_STATUS_REFRESH_MS ?
                              LCD_STATUS_REFRESH_MS - elapsed : 1U);
        }
        lcd_display_debug.stage = LCD_DISPLAY_TRANSFER_FAILED;
        lcd_display_debug.spi_failures++;
        LOG_ERROR("LCD SPI transfer failed; retrying initialization");
        LCD_BSP_DelayMs(1000);
    }
}
