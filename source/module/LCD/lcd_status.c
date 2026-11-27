#include "lcd_status.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *const motor_names[ROBOT_MOTOR_COUNT] = {
    "L1", "L2", "L3-C", "L4-S", "R1", "R2", "R3", "R4-C", "R5-S"
};

uint16_t LCDStatus_RowY(unsigned int row)
{
    static const uint16_t positions[LCD_STATUS_ROWS] = {
        8, 44, 68, 91, 114, 137, 160, 183, 206, 229, 252
    };
    return row < LCD_STATUS_ROWS ? positions[row] : LCD_HEIGHT;
}

static void SetRow(LCDStatusPage_t *page, unsigned int row,
                   const char *text, uint16_t color)
{
    size_t length = strlen(text);
    if (length > LCD_STATUS_COLUMNS) {
        length = LCD_STATUS_COLUMNS;
    }
    memset(page->text[row], ' ', LCD_STATUS_COLUMNS);
    /* 按字符单元居中；表格使用固定列宽，数值变化不会破坏列对齐。 */
    memcpy(page->text[row] + (LCD_STATUS_COLUMNS - length) / 2U, text, length);
    page->text[row][LCD_STATUS_COLUMNS] = '\0';
    page->color[row] = color;
}

/* 不依赖 newlib 的浮点 printf；非有限值及超范围值不作为正常数字显示。 */
static bool FormatValue(float value, unsigned int decimals, char result[12])
{
    if (!isfinite(value) || fabsf(value) > 9999.0f || decimals > 2U) {
        (void)snprintf(result, 12, "BAD");
        return false;
    }
    long scale = decimals == 1U ? 10L : 100L;
    long scaled = lroundf(fabsf(value) * (float)scale);
    const char *sign = signbit(value) && scaled != 0 ? "-" : "";
    unsigned int whole = (unsigned int)(scaled / scale) % 10000U;
    if (decimals == 1U) {
        (void)snprintf(result, 12, "%s%u.%u", sign, whole, (unsigned int)scaled % 10U);
    } else {
        (void)snprintf(result, 12, "%s%u.%02u", sign, whole, (unsigned int)scaled % 100U);
    }
    return true;
}

void LCDStatus_BuildPage(const MotorFeedback_t *feedback,
                         const RobotControlStatus_t *control,
                         bool host_online, uint32_t now_ms, LCDStatusPage_t *page)
{
    if (page == NULL) {
        return;
    }
    bool feedback_live = feedback != NULL &&
                         now_ms - feedback->publish_time_ms <= LCD_STATUS_SNAPSHOT_TIMEOUT_MS;
    bool control_live = control != NULL &&
                        now_ms - control->publish_time_ms <= LCD_STATUS_SNAPSHOT_TIMEOUT_MS;
    char line[LCD_STATUS_COLUMNS + 1U];
    const char *mode = "START";
    if (control_live) {
        switch (control->mode) {
            case ROBOT_MODE_IDLE: mode = "HOME"; break;
            case ROBOT_MODE_TEACH: mode = "TEACH"; break;
            case ROBOT_MODE_RL: mode = "RL"; break;
            default: mode = "UNKNOWN"; break;
        }
    } else if (control != NULL) {
        mode = "OLD";
    }
    const char *remote = control_live ? (control->remote_online ? "OK" : "OFF") : "--";
    (void)snprintf(line, sizeof(line), "MODE:%s RC:%s HOST:%s",
                   mode, remote, host_online ? "OK" : "OFF");
    uint16_t header_color = !control_live ? LCD_YELLOW :
                            (control->remote_online ? LCD_CYAN : LCD_RED);
    SetRow(page, LCD_STATUS_HEADER_ROW, line, header_color);
    (void)snprintf(line, sizeof(line), "%-5s %7s %8s  %4s", "MOTOR", "DEG", "Nm", "ST");
    SetRow(page, LCD_STATUS_TABLE_ROW, line, LCD_CYAN);

    for (unsigned int i = 0; i < ROBOT_MOTOR_COUNT; i++) {
        char angle[12] = "--";
        char torque[12] = "--";
        char state[6];
        uint16_t color = LCD_WHITE;
        const MotorFeedbackItem_t *motor = feedback != NULL ? &feedback->motor[i] : NULL;
        bool fresh = feedback_live && motor->valid &&
                     now_ms - motor->last_receive_time_ms <= ROBOT_MOTOR_FEEDBACK_TIMEOUT_MS;
        if (fresh) {
            bool angle_ok = FormatValue(motor->position * (180.0f / 3.1415926f), 1, angle);
            bool torque_ok = FormatValue(motor->torque, 2, torque);
            if (!angle_ok || !torque_ok) {
                (void)snprintf(state, sizeof(state), "BAD");
                color = LCD_RED;
            } else if (motor->error_code == 1U) {
                (void)snprintf(state, sizeof(state), "ON");
            } else if (motor->error_code == 0U) {
                (void)snprintf(state, sizeof(state), "DIS");
                color = LCD_YELLOW;
            } else {
                bool fault = motor->error_code >= 0x8U && motor->error_code <= 0xEU;
                (void)snprintf(state, sizeof(state), "%c%02X", fault ? 'E' : 'U', motor->error_code);
                color = fault ? LCD_RED : LCD_YELLOW;
            }
        } else {
            (void)snprintf(state, sizeof(state), "%s", feedback == NULL ? "WAIT" : "OLD");
            color = LCD_YELLOW;
        }
        (void)snprintf(line, sizeof(line), "%-5.5s %7.7s %8.8s  %4.4s", motor_names[i], angle, torque, state);
        SetRow(page, i + LCD_STATUS_MOTOR_FIRST_ROW, line, color);
    }
}
