#include "HostComm.h"
#include "MotorFeedback.h"
#include "MotorControl.h"
#include "RLControl.h"
#include "queue.h"
#include "usart.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdatomic.h>

#define HOST_RX_FLAG 1U
#define HOST_RX_BUDGET 512U

volatile HostCommDiagnostics_t host_comm_diagnostics;
volatile RLCommand_t host_observed_target;
static HostLink_t host_link;
static atomic_bool host_session_online;
static osThreadId_t host_thread;
extern osMessageQueueId_t RLCommandQueueHandle;

bool HostComm_IsOnline(void)
{
    return atomic_load_explicit(&host_session_online, memory_order_relaxed);
}

static void NotifyFromISR(void)
{
    if (host_thread != NULL) {
        (void)osThreadFlagsSet(host_thread, HOST_RX_FLAG);
    }
}

static void PublishHostState(void)
{
    atomic_store_explicit(&host_session_online, host_link.session_valid, memory_order_relaxed);
    RLCommand_t target;
    if (HostLink_TakeObservedTarget(&host_link, &target)) {
        host_observed_target = target;
    }
    RLControl_SetHostSession(host_link.session_generation);
    if (HostLink_TakeCommand(&host_link, &target)) {
        xQueueOverwrite((QueueHandle_t)RLCommandQueueHandle, &target);
    }
}

void HostComm_Task(void *argument)
{
    (void)argument;
    configASSERT(RLCommandQueueHandle != NULL);
    configASSERT(osMessageQueueGetCapacity(RLCommandQueueHandle) == 1U);
    configASSERT(osMessageQueueGetMsgSize(RLCommandQueueHandle) == sizeof(RLCommand_t));
    host_thread = osThreadGetId();
    uart_port_t *port = NULL;
    const uart_port_config_t config = {
        .huart = &huart10,
        .notify_from_isr = NotifyFromISR
    };
    if (uart_port_open(&config, &port) != UART_OK) {
        host_comm_diagnostics.init_failures++;
    }
    HostLink_Init(&host_link, port);
    uint32_t last_feedback_ms = HAL_GetTick();
    uint8_t received[128];
    for (;;) {
        uint32_t now = HAL_GetTick();
        RobotControlStatus_t control;
        bool have_control = MotorControl_GetStatus(&control);
        HostLink_UpdateControl(&host_link, have_control ? &control : NULL, now);
        if (uart_port_poll(port, now)) {
            HostLink_ResetInput(&host_link);
        }
        for (size_t budget = 0; budget < HOST_RX_BUDGET;) {
            size_t size = uart_port_read(port, received, sizeof(received));
            if (size == 0U) {
                break;
            }
            HostLink_Feed(&host_link, received, size, now);
            budget += size;
        }
        HostLink_Expire(&host_link, now);
        PublishHostState();
        HostLink_SendHeartbeatReply(&host_link, now);
        if (now - last_feedback_ms >= HOST_FEEDBACK_PERIOD_MS) {
            last_feedback_ms = now;
            MotorFeedback_t feedback;
            bool have_feedback = MotorFeedback_GetLatest(&feedback);
            HostLink_SendFeedback(&host_link, have_feedback ? &feedback : NULL,
                                  have_control ? &control : NULL, now);
        }
        HostLinkStats_t stats;
        HostLink_GetStats(&host_link, &stats);
        host_comm_diagnostics.link = stats;
        uart_port_stats_t uart_stats;
        uart_port_get_stats(port, &uart_stats);
        host_comm_diagnostics.uart = uart_stats;
        host_comm_diagnostics.stack_free_bytes = osThreadGetStackSpace(host_thread);
        (void)osThreadFlagsWait(HOST_RX_FLAG, osFlagsWaitAny, pdMS_TO_TICKS(5));
        osDelay(1);
    }
}
