#ifndef LCD_STATUS_H
#define LCD_STATUS_H

#include "lcd.h"
#include "robot_messages.h"

#define LCD_STATUS_ROWS 11U
#define LCD_STATUS_COLUMNS (LCD_WIDTH / 8U)
#define LCD_STATUS_DIVIDER_X 12U
#define LCD_STATUS_DIVIDER_Y 36U
#define LCD_STATUS_DIVIDER_WIDTH (LCD_WIDTH - 2U * LCD_STATUS_DIVIDER_X)
#define LCD_STATUS_HEADER_ROW 0U
#define LCD_STATUS_TABLE_ROW 1U
#define LCD_STATUS_MOTOR_FIRST_ROW 2U
#define LCD_STATUS_SNAPSHOT_TIMEOUT_MS 100U
#define LCD_STATUS_REFRESH_MS 500U

typedef struct {
    char text[LCD_STATUS_ROWS][LCD_STATUS_COLUMNS + 1U];
    uint16_t color[LCD_STATUS_ROWS];
} LCDStatusPage_t;

/* 单行模式/链路、表头和九电机的像素纵坐标。 */
uint16_t LCDStatus_RowY(unsigned int row);

/* 纯显示转换：允许任一快照为空。不会收队列、修改目标或发送电机命令。 */
void LCDStatus_BuildPage(const MotorFeedback_t *feedback,
                         const RobotControlStatus_t *control,
                         bool host_online, uint32_t now_ms, LCDStatusPage_t *page);

#endif
