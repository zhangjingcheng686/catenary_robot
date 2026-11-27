#include "uart_bsp.h"
#include "uart_api.h"
#include "main.h"
#include "usart.h"
#include <stdatomic.h>


/* Generic buffered UART ports. DMA storage is board-owned and independent of protocol. */
typedef struct {
    uint8_t rx[UART_DMA_RX_SIZE];
    uint8_t tx[UART_TX_CAPACITY];
} UartDmaStorage_t;
static UartDmaStorage_t uart_dma_storage[UART_BUFFERED_PORT_COUNT]
    __attribute__((section(".dma_buffer"), aligned(32)));

struct uart_port {
    UART_HandleTypeDef *huart;
    uint8_t *dma_rx, *dma_tx;
    uint8_t rx_ring[UART_RX_RING_SIZE];
    atomic_uint ring_write, ring_read;
    atomic_bool overflowed, error_pending, rx_running, tx_busy;
    atomic_uint rx_bytes, rx_overflows, uart_errors;
    uint32_t rx_restarts, tx_errors, tx_timeouts, tx_started_ms, retry_ms;
    uint16_t dma_position;
    bool initialized;
    void (*notify_hook)(void);
};
static uart_port_t buffered_ports[UART_BUFFERED_PORT_COUNT];

static bool ValidBufferedPort(const uart_port_t *port)
{
    for (size_t i = 0; i < UART_BUFFERED_PORT_COUNT; i++) {
        if (port == &buffered_ports[i]) {
            return port->initialized;
        }
    }
    return false;
}

static uart_port_t *FindBufferedPort(const UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return NULL;
    }
    for (size_t i = 0; i < UART_BUFFERED_PORT_COUNT; i++) {
        uart_port_t *port = &buffered_ports[i];
        if (port->initialized && port->huart->Instance == huart->Instance) {
            return port;
        }
    }
    return NULL;
}

bool uart_bsp_port_owns(const UART_HandleTypeDef *huart)
{
    return FindBufferedPort(huart) != NULL;
}

static uart_status_t ConvertStatus(HAL_StatusTypeDef status)
{
    switch (status) {
        case HAL_OK: return UART_OK;
        case HAL_BUSY: return UART_BUSY;
        case HAL_TIMEOUT: return UART_TIMEOUT;
        default: return UART_ERROR;
    }
}

_Static_assert(ATOMIC_INT_LOCK_FREE == 2 && ATOMIC_BOOL_LOCK_FREE == 2,
               "UART transport requires lock-free atomics");
_Static_assert((UART_RX_RING_SIZE & (UART_RX_RING_SIZE - 1U)) == 0U,
               "Ring size must be a power of two");
_Static_assert(UART_DMA_RX_SIZE % 32U == 0U && UART_TX_CAPACITY % 32U == 0U,
               "Each port's DMA buffers must occupy complete cache lines");

static void Notify(uart_port_t *port)
{
    if (port->notify_hook != NULL) {
        port->notify_hook();
    }
}

static void InvalidateRx(uart_port_t *port, size_t offset, size_t size)
{
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U && size != 0U) {
        uintptr_t first = (uintptr_t)(port->dma_rx + offset) & ~(uintptr_t)31U;
        uintptr_t end = ((uintptr_t)(port->dma_rx + offset + size) + 31U) & ~(uintptr_t)31U;
        SCB_InvalidateDCache_by_Addr((uint32_t *)first, (int32_t)(end - first));
    }
}

static HAL_StatusTypeDef StartReceive(uart_port_t *port)
{
    port->dma_position = 0;
    /* CPU never writes RX storage while DMA runs. */
    InvalidateRx(port, 0, UART_DMA_RX_SIZE);
    __DSB();
    atomic_store(&port->rx_running, true);
    HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_DMA(port->huart, port->dma_rx, UART_DMA_RX_SIZE);
    if (result != HAL_OK) {
        atomic_store(&port->rx_running, false);
    }
    return result;
}


uart_status_t uart_bsp_port_open(const uart_port_config_t *config, uart_port_t **output)
{
    if (output == NULL) {
        return UART_ERROR;
    }
    *output = NULL;
    if (config == NULL || config->huart == NULL || config->huart->hdmarx == NULL ||
        config->huart->hdmatx == NULL || config->huart->hdmarx->Init.Mode != DMA_CIRCULAR) {
        return UART_ERROR;
    }
    if (FindBufferedPort(config->huart) != NULL) {
        return UART_BUSY;
    }
    for (size_t i = 0; i < UART_BUFFERED_PORT_COUNT; i++) {
        uart_port_t *port = &buffered_ports[i];
        if (port->initialized) {
            continue;
        }
        __HAL_RCC_D2SRAM1_CLK_ENABLE();
        port->huart = config->huart;
        port->dma_rx = uart_dma_storage[i].rx;
        port->dma_tx = uart_dma_storage[i].tx;
        port->notify_hook = config->notify_from_isr;
        port->initialized = true;
        *output = port;
        port->retry_ms = HAL_GetTick();
        /* Keep a valid port on initial DMA failure so poll can retry reception. */
        return ConvertStatus(StartReceive(port));
    }
    return UART_BUSY;
}

static void CopyReceived(uart_port_t *port, size_t offset, size_t size)
{
    if (size == 0U || atomic_load(&port->overflowed)) {
        return;
    }
    uint32_t write = atomic_load(&port->ring_write);
    uint32_t read = atomic_load(&port->ring_read);
    if (size > UART_RX_RING_SIZE - (uint32_t)(write - read)) {
        atomic_fetch_add(&port->rx_overflows, 1U);
        atomic_store(&port->overflowed, true);
        return;
    }
    InvalidateRx(port, offset, size);
    for (size_t i = 0; i < size; i++) {
        port->rx_ring[(write + i) & (UART_RX_RING_SIZE - 1U)] = port->dma_rx[offset + i];
    }
    atomic_store(&port->ring_write, write + (uint32_t)size);
    atomic_fetch_add(&port->rx_bytes, (uint32_t)size);
}

static void BufferedRxEvent(uart_port_t *port)
{
    if (!atomic_load(&port->rx_running) || atomic_load(&port->error_pending)) {
        return;
    }
    /* Read the live DMA position, avoiding duplicated data from delayed HT/IDLE callbacks. */
    uint16_t position = (uint16_t)(UART_DMA_RX_SIZE - __HAL_DMA_GET_COUNTER(port->huart->hdmarx));
    if (position >= UART_DMA_RX_SIZE) {
        position = 0;
    }
    if (position < port->dma_position) {
        CopyReceived(port, port->dma_position, UART_DMA_RX_SIZE - port->dma_position);
        CopyReceived(port, 0, position);
    } else {
        CopyReceived(port, port->dma_position, position - port->dma_position);
    }
    port->dma_position = position;
    Notify(port);
}

static void BufferedError(uart_port_t *port)
{
    atomic_fetch_add(&port->uart_errors, 1U);
    atomic_store(&port->error_pending, true);
    atomic_store(&port->rx_running, false);
    Notify(port);
}

static void BufferedTxComplete(uart_port_t *port)
{
    atomic_store(&port->tx_busy, false);
    Notify(port);
}

bool uart_bsp_port_poll(uart_port_t *port, uint32_t now_ms)
{
    bool discontinuity = false;
    if (!ValidBufferedPort(port)) {
        return false;
    }
    if (atomic_exchange(&port->error_pending, false)) {
        /* All HAL abort/restart work is deferred out of interrupt context. */
        (void)HAL_UART_AbortReceive(port->huart);
        (void)HAL_UART_AbortTransmit(port->huart);
        atomic_store(&port->tx_busy, false);
        atomic_store(&port->ring_read, atomic_load(&port->ring_write));
        atomic_store(&port->overflowed, false);
        port->retry_ms = now_ms - 100U;
        discontinuity = true;
    }
    if (atomic_load(&port->overflowed)) {
        /* Producer remains stopped until the unread prefix has been discarded. */
        atomic_store(&port->ring_read, atomic_load(&port->ring_write));
        atomic_store(&port->overflowed, false);
        discontinuity = true;
    }
    if (!atomic_load(&port->rx_running) && now_ms - port->retry_ms >= 100U) {
        port->retry_ms = now_ms;
        if (StartReceive(port) == HAL_OK) {
            port->rx_restarts++;
        }
        discontinuity = true;
    }
    if (atomic_load(&port->tx_busy) && now_ms - port->tx_started_ms > 100U) {
        (void)HAL_UART_AbortTransmit(port->huart);
        atomic_store(&port->tx_busy, false);
        port->tx_timeouts++;
    }
    return discontinuity;
}

size_t uart_bsp_port_read(uart_port_t *port, uint8_t *data, size_t capacity)
{
    if (!ValidBufferedPort(port) || data == NULL) {
        return 0;
    }
    uint32_t read = atomic_load(&port->ring_read);
    uint32_t available = atomic_load(&port->ring_write) - read;
    size_t size = available < capacity ? available : capacity;
    for (size_t i = 0; i < size; i++) {
        data[i] = port->rx_ring[(read + i) & (UART_RX_RING_SIZE - 1U)];
    }
    atomic_store(&port->ring_read, read + (uint32_t)size);
    return size;
}

uart_status_t uart_bsp_port_send(uart_port_t *port, const uint8_t *data, size_t size, uint32_t now_ms)
{
    if (!ValidBufferedPort(port) || data == NULL || size == 0U || size > UART_TX_CAPACITY) {
        return UART_ERROR;
    }
    bool expected = false;
    if (!atomic_compare_exchange_strong(&port->tx_busy, &expected, true)) {
        return UART_BUSY;
    }
    memcpy(port->dma_tx, data, size);
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_CleanDCache_by_Addr((uint32_t *)port->dma_tx, (int32_t)((size + 31U) & ~31U));
    }
    __DSB();
    port->tx_started_ms = now_ms;
    HAL_StatusTypeDef result = HAL_UART_Transmit_DMA(port->huart, port->dma_tx, (uint16_t)size);
    if (result != HAL_OK) {
        atomic_store(&port->tx_busy, false);
        port->tx_errors++;
    }
    return ConvertStatus(result);
}

void uart_bsp_port_get_stats(const uart_port_t *port, uart_port_stats_t *stats)
{
    if (stats == NULL) {
        return;
    }
    if (!ValidBufferedPort(port)) {
        *stats = (uart_port_stats_t){0};
        return;
    }
    *stats = (uart_port_stats_t){
        .rx_bytes = atomic_load(&port->rx_bytes),
        .rx_overflows = atomic_load(&port->rx_overflows),
        .uart_errors = atomic_load(&port->uart_errors),
        .rx_restarts = port->rx_restarts, .tx_errors = port->tx_errors, .tx_timeouts = port->tx_timeouts
    };
}

// ⚠️ 新增：保存每个UART的原始缓冲区大小
static uint16_t uart1_buffer_size = 0;
static uint16_t uart2_buffer_size = 0;
static uint16_t uart3_buffer_size = 0;
static uint16_t uart5_buffer_size = 0;
static uint16_t uart7_buffer_size = 0;
static uint16_t uart10_buffer_size = 0;

// ⚠️ 新增：在初始化时保存缓冲区大小的函数
void uart_save_buffer_size(UART_HandleTypeDef *huart, uint16_t size)
{
	switch ((unsigned long)huart->Instance)
	{
	case (unsigned long)UART5_BASE:
		uart5_buffer_size = size;
		break;
	case (unsigned long)UART7_BASE:
		uart7_buffer_size = size;
		break;
	case (unsigned long)USART1_BASE:
		uart1_buffer_size = size;
		break;
	case (unsigned long)USART2_BASE:
		uart2_buffer_size = size;
		break;
	case (unsigned long)USART3_BASE:
		uart3_buffer_size = size;
		break;
	case (unsigned long)USART10_BASE:
		uart10_buffer_size = size;
		break;
	default:
		break;
	}
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	uart_port_t *port = FindBufferedPort(huart);
	if (port != NULL) {
		BufferedRxEvent(port);
		return;
	}
	switch ((unsigned long)huart->Instance)
	{
	case (unsigned long)UART5_BASE:
		if (uart_rx_cheak(uart5_msg) != UART_OK) { return; }
		uart5_msg->rx_msg->Len = Size;  // 这是实际接收到的字节数
		// ✅ 修复：使用保存的原始缓冲区大小，而不是 Len * 2
		HAL_UARTEx_ReceiveToIdle_IT(uart5_msg->rx_msg->huart, 
									uart5_msg->rx_msg->pBuffer, 
									uart5_buffer_size);
		uart5_msg->count++;
		uart5_msg->time = 0;
		if (uart5_rx_hook != NULL)
		{
			uart5_rx_hook(uart5_msg->rx_msg->pBuffer, Size);
		}
		break;

	case (unsigned long)UART7_BASE:
		if (uart_rx_cheak(uart7_msg) != UART_OK) { return; }
		uart7_msg->rx_msg->Len = Size;
		HAL_UARTEx_ReceiveToIdle_IT(uart7_msg->rx_msg->huart, 
									uart7_msg->rx_msg->pBuffer, 
									uart7_buffer_size);
		uart7_msg->count++;
		uart7_msg->time = 0;
		if (uart7_rx_hook != NULL)
		{
			uart7_rx_hook(uart7_msg->rx_msg->pBuffer, Size);
		}
		break;

	case (unsigned long)USART1_BASE:
		if (uart_rx_cheak(uart1_msg) != UART_OK) { return; }
		uart1_msg->rx_msg->Len = Size;
		HAL_UARTEx_ReceiveToIdle_IT(uart1_msg->rx_msg->huart, 
									uart1_msg->rx_msg->pBuffer, 
									uart1_buffer_size);
		uart1_msg->count++;
		uart1_msg->time = 0;
		if (uart1_rx_hook != NULL)
		{
			uart1_rx_hook(uart1_msg->rx_msg->pBuffer, Size);
		}
		break;

	case (unsigned long)USART2_BASE:
		if (uart_rx_cheak(uart2_msg) != UART_OK) { return; }
		uart2_msg->rx_msg->Len = Size;
		HAL_UARTEx_ReceiveToIdle_IT(uart2_msg->rx_msg->huart, 
									uart2_msg->rx_msg->pBuffer, 
									uart2_buffer_size);
		uart2_msg->count++;
		uart2_msg->time = 0;
		if (uart2_rx_hook != NULL)
		{
			uart2_rx_hook(uart2_msg->rx_msg->pBuffer, Size);
		}
		break;

	case (unsigned long)USART3_BASE:
		if (uart_rx_cheak(uart3_msg) != UART_OK) { return; }
		uart3_msg->rx_msg->Len = Size;
		HAL_UARTEx_ReceiveToIdle_IT(uart3_msg->rx_msg->huart, 
									uart3_msg->rx_msg->pBuffer, 
									uart3_buffer_size);
		uart3_msg->count++;
		uart3_msg->time = 0;
		if (uart3_rx_hook != NULL)
		{
			uart3_rx_hook(uart3_msg->rx_msg->pBuffer, Size);
		}
		break;

	case (unsigned long)USART10_BASE:
        if (uart_rx_cheak(uart10_msg) != UART_OK) { return; }
        uart10_msg->rx_msg->Len = Size;
        HAL_UARTEx_ReceiveToIdle_IT(huart, uart10_msg->rx_msg->pBuffer, uart10_buffer_size);
        uart10_msg->count++;
        uart10_msg->time = 0;
        if (uart10_rx_hook != NULL) {
            uart10_rx_hook(uart10_msg->rx_msg->pBuffer, Size);
        }
        break;
	default:
		break;
	}
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	uart_port_t *port = FindBufferedPort(huart);
	if (port != NULL) {
		BufferedError(port);
		return;
	}
	switch ((unsigned long)huart->Instance)
	{
	case (unsigned long)UART5_BASE:
		if (uart_rx_cheak(uart5_msg) != UART_OK) { return; }
		HAL_UARTEx_ReceiveToIdle_IT(uart5_msg->rx_msg->huart, 
									uart5_msg->rx_msg->pBuffer, 
									uart5_buffer_size);
		break;
	case (unsigned long)UART7_BASE:
		if (uart_rx_cheak(uart7_msg) != UART_OK) { return; }
		HAL_UARTEx_ReceiveToIdle_IT(uart7_msg->rx_msg->huart, 
									uart7_msg->rx_msg->pBuffer, 
									uart7_buffer_size);
		break;
	case (unsigned long)USART1_BASE:
		if (uart_rx_cheak(uart1_msg) != UART_OK) { return; }
		HAL_UARTEx_ReceiveToIdle_IT(uart1_msg->rx_msg->huart, 
									uart1_msg->rx_msg->pBuffer, 
									uart1_buffer_size);
		break;
	case (unsigned long)USART2_BASE:
		if (uart_rx_cheak(uart2_msg) != UART_OK) { return; }
		HAL_UARTEx_ReceiveToIdle_IT(uart2_msg->rx_msg->huart, 
									uart2_msg->rx_msg->pBuffer, 
									uart2_buffer_size);
		break;
	case (unsigned long)USART3_BASE:
		if (uart_rx_cheak(uart3_msg) != UART_OK) { return; }
		HAL_UARTEx_ReceiveToIdle_IT(uart3_msg->rx_msg->huart, 
									uart3_msg->rx_msg->pBuffer, 
									uart3_buffer_size);
		break;
	case (unsigned long)USART10_BASE:
        if (uart_rx_cheak(uart10_msg) != UART_OK) { return; }
        HAL_UARTEx_ReceiveToIdle_IT(huart, uart10_msg->rx_msg->pBuffer, uart10_buffer_size);
        break;
	default:
		break;
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	uart_port_t *port = FindBufferedPort(huart);
	if (port != NULL) {
		BufferedTxComplete(port);
	}
}
