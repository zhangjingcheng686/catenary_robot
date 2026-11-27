#ifndef __UART_API_H__
#define __UART_API_H__

#include "main.h"
#include <stdbool.h>
#include <stddef.h>

typedef struct
{
    UART_HandleTypeDef *huart;
    uint8_t *pBuffer;
    uint16_t Len; // 接收初始化时为缓冲区容量，接收回调中为实际长度；发送时为数据长度
}uart_msg_t;

typedef struct
{
    uart_msg_t *rx_msg;
    uint32_t count; //接收计数
    uint16_t time; //超时时间
}uart_rx_t;

typedef enum
{
    UART_OK = 0,
    UART_ERROR,
    UART_TIMEOUT,
    UART_BUSY
}uart_status_t;

/* Buffered byte I/O. The board implementation currently uses circular RX DMA.
 * Existing uart_rx_init / uart_tx_send_IT callers keep their interrupt transport. */
typedef struct uart_port uart_port_t;
typedef struct {
    UART_HandleTypeDef *huart;
    void (*notify_from_isr)(void);
} uart_port_config_t;

typedef struct {
    uint32_t rx_bytes;
    uint32_t rx_overflows;
    uint32_t uart_errors;
    uint32_t rx_restarts;
    uint32_t tx_errors;
    uint32_t tx_timeouts;
} uart_port_stats_t;

#define UART_BUFFERED_PORT_COUNT 2U
#define UART_DMA_RX_SIZE 1024U
#define UART_RX_RING_SIZE 2048U
#define UART_TX_CAPACITY 288U

/* Open/read/send/poll/stats are called by one owning task per port. */
uart_status_t uart_port_open(const uart_port_config_t *config, uart_port_t **port);
bool uart_port_poll(uart_port_t *port, uint32_t now_ms);
size_t uart_port_read(uart_port_t *port, uint8_t *data, size_t capacity);
uart_status_t uart_port_send(uart_port_t *port, const uint8_t *data, size_t size, uint32_t now_ms);
void uart_port_get_stats(const uart_port_t *port, uart_port_stats_t *stats);

extern uart_rx_t* uart5_msg;
extern uart_rx_t* uart7_msg;
extern uart_rx_t* uart1_msg;
extern uart_rx_t* uart2_msg;
extern uart_rx_t* uart3_msg;
extern uart_rx_t* uart10_msg;

extern void (*uart5_rx_hook)(uint8_t *pData, uint32_t size);
extern void (*uart7_rx_hook)(uint8_t *pData, uint32_t size);
extern void (*uart1_rx_hook)(uint8_t *pData, uint32_t size);
extern void (*uart2_rx_hook)(uint8_t *pData, uint32_t size);
extern void (*uart3_rx_hook)(uint8_t *pData, uint32_t size);
extern void (*uart10_rx_hook)(uint8_t *pData, uint32_t size);

uart_status_t uart_rx_cheak(uart_rx_t *uart_rx_msg);
uart_status_t uart_msg_cheak(uart_msg_t *rx_msg);
uart_status_t uart_rx_init(uart_rx_t* uart_rx_msg);
uart_status_t uart_tx_send_IT(uart_msg_t *uart_msg);
uart_status_t uart_rx_hook_reg(uart_rx_t *uart_rx_msg, void (*hook)(uint8_t *pData, uint32_t size));

#endif /* __UART_API_H__ */
