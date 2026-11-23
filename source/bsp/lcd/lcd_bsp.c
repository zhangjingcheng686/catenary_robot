#include "lcd_bsp.h"
#include "main.h"
#include "spi.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"

#define LCD_SPI_TIMEOUT_MS  20U

void LCD_BSP_DelayMs(uint32_t milliseconds)
{
    TickType_t ticks = pdMS_TO_TICKS(milliseconds);
    osDelay(ticks > 0U ? ticks : 1U);
}

void LCD_BSP_SetBacklight(bool enabled)
{
    HAL_GPIO_WritePin(LCD_BLK_GPIO_Port, LCD_BLK_Pin,
                      enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void LCD_BSP_Reset(void)
{
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin, GPIO_PIN_RESET);
    LCD_BSP_DelayMs(100);
    HAL_GPIO_WritePin(LCD_RES_GPIO_Port, LCD_RES_Pin, GPIO_PIN_SET);
    LCD_BSP_DelayMs(100);
}

bool LCD_BSP_WriteCommand(uint8_t command, const uint8_t *data, uint16_t length)
{
    /* SPI 的长度配置和使能顺序由 HAL_SPI_Transmit 负责，禁止提前使能。 */
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi1, &command, 1, LCD_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_SET);
    if (status == HAL_OK && length > 0U) {
        status = HAL_SPI_Transmit(&hspi1, data, length, LCD_SPI_TIMEOUT_MS);
    }
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

bool LCD_BSP_WriteData(const uint8_t *data, uint16_t length)
{
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_SET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi1, data, length, LCD_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
    return status == HAL_OK;
}
