#ifndef UARTALL
#define UARTALL

#include "usart.h"
#include "uart_api.h"
#include "string.h"
#include "stdio.h"
#include "stdlib.h"
// #include "arm_math.h"
// #include "arm_const_structs.h"

void uart_save_buffer_size(UART_HandleTypeDef *huart, uint16_t size);
bool uart_bsp_port_owns(const UART_HandleTypeDef *huart);
uart_status_t uart_bsp_port_open(const uart_port_config_t *config, uart_port_t **port);
bool uart_bsp_port_poll(uart_port_t *port, uint32_t now_ms);
size_t uart_bsp_port_read(uart_port_t *port, uint8_t *data, size_t capacity);
uart_status_t uart_bsp_port_send(uart_port_t *port, const uint8_t *data, size_t size, uint32_t now_ms);
void uart_bsp_port_get_stats(const uart_port_t *port, uart_port_stats_t *stats);
#endif // !UARTALL
