#ifndef HOST_LINK_H
#define HOST_LINK_H
#include "host_protocol.h"
#include "robot_messages.h"
#include "uart_api.h"
#define HOST_SCHEMA_VERSION 2U
#define HOST_TARGET_PAYLOAD_SIZE 56U
#define HOST_FEEDBACK_BASE_PAYLOAD_SIZE 148U
#define HOST_FEEDBACK_PAYLOAD_SIZE 149U
#define HOST_FEEDBACK_COMPACT_SIZE 143U
#define HOST_SESSION_TIMEOUT_MS 500U
#define HOST_REFERENCE_HISTORY 32U

typedef struct {
    uint32_t valid_frames, crc_errors, format_errors, partial_timeouts;
    uint32_t rejected_commands, observed_targets, queued_targets;
    uint32_t heartbeat_requests, heartbeat_replies, session_requests;
    uint32_t feedback_sent, feedback_skipped, tx_failures;
    uint32_t last_valid_receive_ms, last_target_sequence;
    uint32_t duplicate_or_old, missing_sequences;
    uint8_t last_rejection;
} HostLinkStats_t;

typedef struct {
    uint32_t sequence, sample_time_ms, control_epoch;
    uint16_t valid_mask;
} HostReference_t;

typedef struct {
    uart_port_t *uart;
    HostParser_t parser;
    HostLinkStats_t stats;
    RLCommand_t observed_target, command;
    RobotControlStatus_t control;
    HostReference_t history[HOST_REFERENCE_HISTORY];
    uint32_t history_written, receive_time_ms;
    uint32_t session_id, session_generation, last_session_ms, last_generated_ms;
    uint16_t heartbeat_sequence, session_reply_sequence, feedback_sequence, last_sequence;
    bool heartbeat_pending, session_reply_pending, target_seen, target_updated;
    bool command_updated, session_valid, have_sequence, control_ready, compact_feedback;
} HostLink_t;

void HostLink_Init(HostLink_t *link, uart_port_t *uart);
void HostLink_UpdateControl(HostLink_t *link, const RobotControlStatus_t *control, uint32_t now_ms);
void HostLink_ResetInput(HostLink_t *link);
void HostLink_Feed(HostLink_t *link, const uint8_t *data, size_t size, uint32_t now_ms);
void HostLink_Expire(HostLink_t *link, uint32_t now_ms);
bool HostLink_TakeObservedTarget(HostLink_t *link, RLCommand_t *target);
bool HostLink_TakeCommand(HostLink_t *link, RLCommand_t *target);
void HostLink_SendHeartbeatReply(HostLink_t *link, uint32_t now_ms);
/* UART_BUSY leaves the wire sequence and reference history unchanged for retry. */
uart_status_t HostLink_SendFeedback(HostLink_t *link, const MotorFeedback_t *feedback,
                                    const RobotControlStatus_t *control, uint32_t now_ms);
void HostLink_GetStats(const HostLink_t *link, HostLinkStats_t *stats);
#endif
