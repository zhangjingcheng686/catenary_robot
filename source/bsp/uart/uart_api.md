# UART 接口说明

本目录统一提供原有中断收发和新增的缓冲收发接口。入口见 [uart_api.h](uart_api.h)，DMA、环形缓冲、缓存处理、错误恢复及中断分发见 [uart_bsp.c](uart_bsp.c)。不再保留上位机专用的 UART 文件。

## 当前串口分工

| 串口 | 用途 |
| --- | --- |
| UART5 | SBUS 遥控器 |
| USART1 | Zigbee 示教器 |
| USART10 | RDK X5 通信：循环 DMA 接收、DMA 发送；H7 基础业务已接入，待实机联调 |

原 `uart_rx_init()` 使用 `HAL_UARTEx_ReceiveToIdle_IT()`；新增缓冲端口在 BSP 中使用循环 DMA。同一套接口通过配置的 `huart` 选择串口，不写死 USART10。DMA 缓冲区放在 RAM_D2，配置与报文说明见 [上下位机通信](../../module/HostComm/host_protocol.md)。

## 新增缓冲端口接口

| 接口 | 职责 |
| --- | --- |
| `uart_port_open(config, &port)` | 配置串口句柄、ISR 通知函数，获得端口对象 |
| `uart_port_read(port, buffer, capacity)` | 取出已缓存字节，不等待 |
| `uart_port_send(port, data, size, now_ms)` | 复制到端口发送区并发起非阻塞发送 |
| `uart_port_poll(port, now_ms)` | 恢复错误、处理超时；返回 true 表示接收数据中断，模块需重置半帧 |
| `uart_port_get_stats(port, &stats)` | 读取该端口独立的统计 |

任务初始化时选择具体串口，随后向模块传递 `uart_port_t *`：

```c
uart_port_t *port = NULL;
const uart_port_config_t config = {
    .huart = &huart10,
    .notify_from_isr = notify_from_isr
};
uart_status_t result = uart_port_open(&config, &port);
```

这个缓冲接口当前采用 RX Circular DMA、TX Normal DMA，CubeMX 必须为所选串口配置相应 DMA 与中断。模块调用 read/send 即可，不使用 HAL 类型、串口编号或 DMA 操作。当前保留 STM32 HAL 配置方式，不进行跨平台改造。

默认提供 2 个静态缓冲端口槽，由 `UART_BUFFERED_PORT_COUNT` 配置；每端口具有独立的 1024 字节 DMA RX、288 字节 DMA TX 和 2048 字节软件接收环。两个槽的 DMA 存储合计 2624 字节，均位于 RAM_D2、32 字节对齐，不占用任务栈。端口在启动时打开、持续使用，不提供运行期关闭和重新分配。

端口打开操作在单一初始化流程中串行完成；同一端口由一个任务调用，ISR 只写入接收环并通知所属任务。重复打开或槽已满返回 UART_BUSY；参数/配置错误返回 UART_ERROR。首次接收启动失败时，若返回的 port 非空，任务仍可调用 poll 重试。发送返回 UART_OK、UART_BUSY、UART_TIMEOUT 或 UART_ERROR；UART_OK 表示已启动，不表示传输完成。

## 数据与生命周期

`uart_msg_t` 保存外设句柄、缓冲区地址与 `Len`，`uart_rx_t` 保存消息指针及接收统计。消息结构体和缓冲区在接收期间必须持续存在，可以使用文件静态变量。每个串口实例只注册一个接收对象。

`Len` 在初始化时必须为缓冲区实际容量，通常传 `sizeof(buffer)`；接收回调会改为本次收到的长度，底层使用另外保存的容量重启接收。发送时，`Len` 表示待发送字节数。

## 初始化示例

下面以未分配业务的 USART2 展示通用接收方式。实际使用时先确认没有其他模块占用，HAL 外设初始化后，在所属任务的初始化阶段调用一次。USART10 已由 HostComm 独占，不要在它上面调用此示例。

```c
#include "uart_api.h"
#include "usart.h"

static uint8_t rx_buffer[100];
static uart_msg_t rx_message;
static uart_rx_t rx_context;

static void receive_hook(uint8_t *data, uint32_t size)
{
    /* 在中断中复制数据或发出通知，后续由任务解析。 */
    (void)data;
    (void)size;
}

static void init_example(void)
{
    rx_message.huart = &huart2;
    rx_message.pBuffer = rx_buffer;
    rx_message.Len = sizeof(rx_buffer);
    rx_context.rx_msg = &rx_message;

    /* 先注册业务钩子，再开启接收，避免启动间隙遗漏业务处理。 */
    if (uart_rx_hook_reg(&rx_context, receive_hook) != UART_OK) {
        Error_Handler();
    }
    if (uart_rx_init(&rx_context) != UART_OK) {
        Error_Handler();
    }
}
```

钩子在 UART 中断路径内执行，应尽快返回，不在其中延时或等待任务。按传入的 `size` 处理字节，接收数据不保证以字符串结束符结尾。

## 发送与返回值

通过 `uart_tx_send_IT()` 发起中断发送。发送缓冲区在传输完成前必须保持有效，不能立即覆盖；接口返回不表示整帧已经发完。

已经由缓冲端口占用的任意串口，都拒绝 `uart_rx_init()` 和 `uart_tx_send_IT()`；已注册中断接收的串口，也不能再打开为缓冲端口。该限制按端口管理，不针对 USART10。

原中断发送封装主要返回参数检查结果，部分 HAL 启动失败或忙状态尚未向上传递；新增 `uart_port_send()` 已向上传递发送状态。SBUS 与示教器继续保持原中断路径。
