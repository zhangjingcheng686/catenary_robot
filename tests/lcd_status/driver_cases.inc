/* Execute the real driver without a panel, recording its SPI-facing writes. */
static uint8_t driver_madctl, driver_columns[4], driver_rows[4], driver_first_pixel[2];
static unsigned int driver_commands, driver_data_calls, driver_data_bytes, driver_delays;
static bool driver_fail_data;

void LCD_BSP_Reset(void) {}
void LCD_BSP_DelayMs(uint32_t milliseconds) { (void)milliseconds; driver_delays++; }
bool LCD_BSP_WriteCommand(uint8_t command, const uint8_t *data, uint16_t length)
{
    driver_commands++;
    if (command == 0x36 && length == 1) driver_madctl = data[0];
    if (command == 0x2A && length == 4) memcpy(driver_columns, data, 4);
    if (command == 0x2B && length == 4) memcpy(driver_rows, data, 4);
    return true;
}
bool LCD_BSP_WriteData(const uint8_t *data, uint16_t length)
{
    if (driver_fail_data) return false;
    if (driver_data_calls == 0U && length >= 2U) memcpy(driver_first_pixel, data, 2);
    driver_data_calls++;
    driver_data_bytes += length;
    return true;
}

#define LCD_DrawString DriverLCD_DrawString
#include "lcd.c"
#undef LCD_DrawString

static void TestDriver(void)
{
    CHECK(LCD_WIDTH == 240U && LCD_HEIGHT == 280U && LCD_STATUS_COLUMNS == 30U);
    CHECK(LCD_Init() && driver_madctl == 0x00U);
    driver_data_calls = driver_data_bytes = driver_delays = 0;
    CHECK(LCD_FillRect(0, 0, LCD_WIDTH, LCD_HEIGHT, 0x1234));
    CHECK(driver_columns[0] == 0 && driver_columns[1] == 0 &&
          driver_columns[2] == 0 && driver_columns[3] == 239);
    CHECK(driver_rows[0] == 0 && driver_rows[1] == 20 &&
          driver_rows[2] == 1 && driver_rows[3] == 43); /* 299 = 0x012b */
    CHECK(driver_data_calls == 280U && driver_data_bytes == 240U * 280U * 2U);
    CHECK(driver_first_pixel[0] == 0x12 && driver_first_pixel[1] == 0x34 && driver_delays == 280U);
    unsigned int before = driver_commands;
    CHECK(!LCD_FillRect(239, 0, 2, 1, 0));
    CHECK(!LCD_FillRect(0, 279, 1, 2, 0) && driver_commands == before);
    CHECK(DriverLCD_DrawString(232, 264, "A", LCD_WHITE, LCD_BLACK));
    CHECK(driver_columns[1] == 232 && driver_columns[3] == 239 &&
          driver_rows[0] == 1 && driver_rows[1] == 28 && driver_rows[3] == 43);
    CHECK(!DriverLCD_DrawString(232, 264, "AB", LCD_WHITE, LCD_BLACK));
    CHECK(!DriverLCD_DrawString(0, 265, "A", LCD_WHITE, LCD_BLACK));
    driver_data_calls = driver_data_bytes = 0;
    CHECK(DriverLCD_DrawString(0, 0, "123456789012345678901234567890", LCD_WHITE, LCD_BLACK));
    CHECK(driver_data_calls == 16U && driver_data_bytes == 30U * 8U * 16U * 2U);
    CHECK(!DriverLCD_DrawString(0, 0, "1234567890123456789012345678901", LCD_WHITE, LCD_BLACK));
    driver_fail_data = true;
    CHECK(!LCD_FillRect(0, 0, 1, 1, 0));
    CHECK(!DriverLCD_DrawString(0, 0, "A", LCD_WHITE, LCD_BLACK));
    driver_fail_data = false;
}
