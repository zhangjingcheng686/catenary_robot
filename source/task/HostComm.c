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

#define HOST_WAKE_FLAG 1U
#define HOST_RX_BUDGET 512U

typedef struct {
    MotorFeedback_t snapshot;
    uint32_t last_sequence;
    bool have_sequence;
    bool pending;
} HostFeedbackTx_t;

volatile HostCommDiagnostics_t host_comm_diagnostics;
volatile RLCommand_t host_observed_target;
static HostLink_t host_link;
static atomic_bool host_session_online;
extern osThreadId_t HostCommHandle;
extern osMessageQueueId_t RLCommandQueueHandle;

bool HostComm_IsOnline(void)
{
    return atomic_load_explicit(&host_session_online, memory_order_relaxed);
}

void HostComm_Notify(void)
{
    if (HostCommHandle != NULL) {
        (void)osThreadFlagsSet(HostCommHandle, HOST_WAKE_FLAG);
    }
}

static void SendHostFrames(HostLink_t *link, HostFeedbackTx_t *tx,
                           const RobotControlStatus_t *control)
{
    if (tx->pending && HAL_GetTick() - tx->snapshot.publish_time_ms >= MOTOR_FEEDBACK_PERIOD_MS) {
        tx->pending = false;
        link->stats.feedback_skipped++;
    }
    if (!tx->pending && MotorFeedback_GetLatest(&tx->snapshot) &&
        (!tx->have_sequence || tx->snapshot.sequence != tx->last_sequence)) {
        if (tx->have_sequence) {
            link->stats.feedback_skipped += tx->snapshot.sequence - tx->last_sequence - 1U;
        }
        tx->last_sequence = tx->snapshot.sequence;
        tx->have_sequence = true;
        tx->pending = true;
    }

    /* Read the clock after peeking, since the sampling task can preempt us. */
    uint32_t now = HAL_GetTick();
    if (tx->pending) {
        if (now - tx->snapshot.publish_time_ms < MOTOR_FEEDBACK_PERIOD_MS) {
            uart_status_t result = HostLink_SendFeedback(link, &tx->snapshot, control, now);
            if (result == UART_BUSY) {
                return;
            }
            if (result == UART_OK) {
                tx->pending = false;
                return;
            }
        }
        tx->pending = false;
        link->stats.feedback_skipped++;
    }
    HostLink_SendHeartbeatReply(link, now);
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
    uart_port_t *port = NULL;
    const uart_port_config_t config = {
        .huart = &huart10,
        .notify_from_isr = HostComm_Notify
    };
    if (uart_port_open(&config, &port) != UART_OK) {
        host_comm_diagnostics.init_failures++;
    }
    HostLink_Init(&host_link, port);
    HostFeedbackTx_t feedback_tx = {0};
    uint8_t received[128];
    for (;;) {
        uint32_t now = HAL_GetTick();
        RobotControlStatus_t control;
        bool have_control = MotorControl_GetStatus(&control);
        HostLink_UpdateControl(&host_link, have_control ? &control : NULL, now);
        if (uart_port_poll(port, now)) {
            HostLink_ResetInput(&host_link);
        }
        size_t budget = 0;
        while (budget < HOST_RX_BUDGET) {
            size_t size = uart_port_read(port, received, sizeof(received));
            if (size == 0U) {
                break;
            }
            HostLink_Feed(&host_link, received, size, now);
            budget += size;
        }
        HostLink_Expire(&host_link, now);
        PublishHostState();
        SendHostFrames(&host_link, &feedback_tx, have_control ? &control : NULL);
        HostLinkStats_t stats;
        HostLink_GetStats(&host_link, &stats);
        host_comm_diagnostics.link = stats;
        uart_port_stats_t uart_stats;
        uart_port_get_stats(port, &uart_stats);
        host_comm_diagnostics.uart = uart_stats;
        host_comm_diagnostics.stack_free_bytes = osThreadGetStackSpace(HostCommHandle);
        if (budget >= HOST_RX_BUDGET) {
            osDelay(1);
        } else {
            (void)osThreadFlagsWait(HOST_WAKE_FLAG, osFlagsWaitAny, pdMS_TO_TICKS(5));
        }
    }
}
