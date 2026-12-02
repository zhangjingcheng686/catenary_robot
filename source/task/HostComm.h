#ifndef HOST_COMM_H
#define HOST_COMM_H

#include "host_link.h"

typedef struct {
    HostLinkStats_t link;
    uint32_t init_failures;
    uint32_t stack_free_bytes;
    uart_port_stats_t uart;
} HostCommDiagnostics_t;

/* Live Watch only; these variables never drive motors. */
extern volatile HostCommDiagnostics_t host_comm_diagnostics;
extern volatile RLCommand_t host_observed_target;
/* 从 H7 侧判断上位机会话是否有效，供 LCD 等任务读取。 */
bool HostComm_IsOnline(void);
/* Wake HostComm after a motor snapshot is published or UART activity occurs. */
void HostComm_Notify(void);
void HostComm_Task(void *argument);

#endif
