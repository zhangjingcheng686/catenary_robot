#ifndef HOST_TEST_MAIN_H
#define HOST_TEST_MAIN_H
#include <stdint.h>
#include <stddef.h>
typedef enum {HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT} HAL_StatusTypeDef;
typedef struct { struct {uint32_t Mode;} Init; uint32_t remaining; } DMA_HandleTypeDef;
typedef struct UART_HandleTypeDef {void *Instance; DMA_HandleTypeDef *hdmarx, *hdmatx;} UART_HandleTypeDef;
typedef struct {uint32_t CCR;} MockSCB_t;
extern MockSCB_t mock_scb;
#define SCB (&mock_scb)
#define SCB_CCR_DC_Msk (1U << 16)
#define DMA_CIRCULAR 1U
#define USART1_BASE 1UL
#define USART2_BASE 2UL
#define USART3_BASE 3UL
#define UART5_BASE 5UL
#define UART7_BASE 7UL
#define USART10_BASE 10UL
#define USART1 ((void *)USART1_BASE)
#define USART2 ((void *)USART2_BASE)
#define USART3 ((void *)USART3_BASE)
#define UART5 ((void *)UART5_BASE)
#define UART7 ((void *)UART7_BASE)
#define USART10 ((void *)USART10_BASE)
#define __HAL_DMA_GET_COUNTER(dma) ((dma)->remaining)
#define __HAL_RCC_D2SRAM1_CLK_ENABLE() ((void)0)
#define __DSB() ((void)0)
void SCB_InvalidateDCache_by_Addr(uint32_t *address, int32_t size);
void SCB_CleanDCache_by_Addr(uint32_t *address, int32_t size);
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *, const uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *, const uint8_t *, uint16_t);
#endif
