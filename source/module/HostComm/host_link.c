#include "host_link.h"
#include <math.h>
#include <string.h>

#define HOST_SESSION_REQUEST_COMPACT 0x01U
#define HOST_FEEDBACK_SUPPORTS_COMPACT 0x20U
#define HOST_FEEDBACK_DIAGNOSTIC_INTERVAL 50U

static void AdvanceSession(HostLink_t *link)
{
    if (++link->session_generation == 0U) { ++link->session_generation; }
    link->command_updated = false;
    link->have_sequence = false;
    link->compact_feedback = false;
}

void HostLink_Init(HostLink_t *link, uart_port_t *uart)
{
    *link = (HostLink_t){.uart = uart};
}

void HostLink_UpdateControl(HostLink_t *link, const RobotControlStatus_t *control, uint32_t now_ms)
{
    link->control_ready = control != NULL && now_ms - control->publish_time_ms <= 100U;
    if (link->control_ready) {
        if (control->control_epoch != link->control.control_epoch) { link->command_updated = false; }
        link->control = *control;
    }
}

void HostLink_ResetInput(HostLink_t *link)
{
    HostProtocol_Reset(&link->parser);
    link->heartbeat_pending = link->session_reply_pending = false;
    link->session_valid = false;
    AdvanceSession(link);
}

static void Reject(HostLink_t *link, RLRejectReason_t reason)
{
    link->stats.rejected_commands++;
    link->stats.last_rejection = (uint8_t)reason;
}

static void HandleFrame(const HostFrame_t *frame, void *context)
{
    HostLink_t *link = context;
    uint32_t now = link->receive_time_ms;
    if (frame->command == HOST_CMD_HEARTBEAT && frame->length == 0U) {
        link->heartbeat_sequence = (uint16_t)frame->sequence;
        link->heartbeat_pending = true;
        link->stats.heartbeat_requests++;
        if (link->session_valid) { link->last_session_ms = now; }
    } else if (frame->command == HOST_CMD_SESSION && frame->length == 8U &&
               frame->payload[0] == HOST_SCHEMA_VERSION &&
               (frame->payload[1] == 0U || frame->payload[1] == HOST_SESSION_REQUEST_COMPACT) &&
               HostProtocol_ReadU16(frame->payload + 2) == 0U &&
               HostProtocol_ReadU32(frame->payload + 4) != 0U) {
        uint32_t id = HostProtocol_ReadU32(frame->payload + 4);
        if (!link->session_valid || id != link->session_id) { AdvanceSession(link); }
        link->session_id = id;
        link->session_valid = true;
        link->compact_feedback = frame->payload[1] == HOST_SESSION_REQUEST_COMPACT;
        link->last_session_ms = now;
        link->session_reply_sequence = (uint16_t)frame->sequence;
        link->session_reply_pending = true;
        link->stats.session_requests++;
    } else if (frame->command == HOST_CMD_TARGET && frame->length == HOST_TARGET_PAYLOAD_SIZE &&
               frame->payload[0] == HOST_SCHEMA_VERSION && frame->payload[1] == 0U &&
               HostProtocol_ReadU16(frame->payload + 2) == 0U) {
        RLCommand_t target = {
            .sequence = frame->sequence, .receive_time_ms = now,
            .session_id = HostProtocol_ReadU32(frame->payload + 4),
            .control_epoch = HostProtocol_ReadU32(frame->payload + 8),
            .generated_time_ms = HostProtocol_ReadU32(frame->payload + 12),
            .reference_sequence = HostProtocol_ReadU32(frame->payload + 16),
            .session_generation = link->session_generation
        };
        for (unsigned int i = 0; i < ROBOT_MOTOR_COUNT; i++) {
            float value = HostProtocol_ReadFloat(frame->payload + 20U + 4U * i);
            if (!isfinite(value)) { Reject(link, RL_REASON_INVALID); return; }
            if (i == 0U || i == 1U || i == 4U || i == 5U || i == 6U) {
                target.motor[i].position = value;
            } else { target.motor[i].torque_ff = value; }
        }
        link->observed_target = target;
        link->target_seen = link->target_updated = true;
        link->stats.observed_targets++;
        link->stats.last_target_sequence = target.sequence;
        if (!link->session_valid || target.session_id != link->session_id) {
            Reject(link, RL_REASON_SESSION); return;
        }
        uint16_t delta = (uint16_t)((uint16_t)target.sequence - link->last_sequence);
        if (link->have_sequence && (delta == 0U || delta >= 0x8000U ||
            (uint32_t)(target.generated_time_ms - link->last_generated_ms) >= 0x80000000U)) {
            link->stats.duplicate_or_old++; Reject(link, RL_REASON_SEQUENCE); return;
        }
        if (link->have_sequence) { link->stats.missing_sequences += delta - 1U; }
        link->last_sequence = (uint16_t)target.sequence;
        link->last_generated_ms = target.generated_time_ms;
        link->have_sequence = true;
        link->last_session_ms = now;
        if (!link->control_ready || link->control.mode != ROBOT_MODE_RL ||
            target.control_epoch != link->control.control_epoch) {
            Reject(link, RL_REASON_MODE); return;
        }
        const HostReference_t *reference = NULL;
        uint32_t count = link->history_written < HOST_REFERENCE_HISTORY ?
                         link->history_written : HOST_REFERENCE_HISTORY;
        for (uint32_t i = 0; i < count; i++) {
            const HostReference_t *item = &link->history[(link->history_written - 1U - i) % HOST_REFERENCE_HISTORY];
            if (item->sequence == target.reference_sequence && item->control_epoch == target.control_epoch) {
                reference = item; break;
            }
        }
        if (reference == NULL || now - reference->sample_time_ms > ROBOT_REFERENCE_TIMEOUT_MS) {
            Reject(link, RL_REASON_REFERENCE); return;
        }
        if (reference->valid_mask != 0x1FFU) { Reject(link, RL_REASON_FEEDBACK); return; }
        target.reference_time_ms = reference->sample_time_ms;
        link->command = target;
        link->command_updated = true;
        link->stats.last_rejection = RL_REASON_NONE;
    } else { Reject(link, RL_REASON_INVALID); return; }
    link->stats.last_valid_receive_ms = now;
}

static uint16_t BuildFeedbackPayload(const HostLink_t *link, const MotorFeedback_t *feedback,
                                     const RobotControlStatus_t *control,
                                     uint8_t payload[HOST_FEEDBACK_PAYLOAD_SIZE], uint32_t now)
{
    bool have_feedback = feedback != NULL;
    bool have_control = control != NULL && now - control->publish_time_ms <= 100U;
    const MotorFeedback_t empty_feedback = {0};
    const RobotControlStatus_t empty_control = {0};
    if (!have_feedback) { feedback = &empty_feedback; }
    if (!have_control) { control = &empty_control; }
    uint32_t snapshot_age = have_feedback ? now - feedback->publish_time_ms : UINT32_MAX;
    bool report_matches = have_control && link->session_valid &&
                          control->rl.session_id == link->session_id;
    payload[0] = HOST_SCHEMA_VERSION;
    payload[1] = (have_feedback ? 1U : 0U) | (have_control ? 2U : 0U) | 4U |
                 HOST_FEEDBACK_SUPPORTS_COMPACT |
                 (link->target_seen ? 8U : 0U) | (link->session_valid ? 16U : 0U);
    payload[2] = have_control ? (uint8_t)control->mode : UINT8_MAX;
    payload[3] = have_control ? control->remote_online : UINT8_MAX;
    HostProtocol_WriteU32(payload + 4, now);
    HostProtocol_WriteU32(payload + 8, feedback->sequence);
    HostProtocol_WriteU32(payload + 12, snapshot_age);
    HostProtocol_WriteU32(payload + 16, link->session_id);
    HostProtocol_WriteU32(payload + 20, have_control ? control->control_epoch : 0U);
    HostProtocol_WriteU16(payload + 24, (uint16_t)link->stats.last_target_sequence);
    HostProtocol_WriteU16(payload + 26, control->rl.applied_sequence);
    payload[28] = (report_matches && control->rl.have_received ? 1U : 0U) |
                  (report_matches && control->rl.have_applied ? 2U : 0U);
    payload[29] = have_control ? control->rl.reason : RL_REASON_WAIT;
    payload[30] = have_control ? control->rl.rejected_motor : UINT8_MAX;
    payload[31] = have_control ? (uint8_t)control->target_status : TARGET_STATUS_WAIT;
    HostProtocol_WriteU32(payload + 32, control->rl.generated_time_ms);
    uint32_t command_age = report_matches && control->rl.have_received ?
                           now - control->rl.receive_time_ms : UINT32_MAX;
    HostProtocol_WriteU16(payload + 36, command_age > UINT16_MAX ? UINT16_MAX : (uint16_t)command_age);
    payload[38] = link->stats.last_rejection;
    payload[39] = have_control && control->mode == ROBOT_MODE_RL &&
                  control->remote_online && link->session_valid ?
                  0x20U | (control->claw_clamped_mask & 3U) : 0U;
    uint16_t mask = 0;
    for (unsigned int i = 0; i < ROBOT_MOTOR_COUNT; i++) {
        const MotorFeedbackItem_t *motor = &feedback->motor[i];
        uint32_t age = have_feedback ? now - motor->last_receive_time_ms : UINT32_MAX;
        bool valid = have_feedback && snapshot_age <= ROBOT_MOTOR_FEEDBACK_TIMEOUT_MS &&
                     motor->valid && age <= ROBOT_MOTOR_FEEDBACK_TIMEOUT_MS &&
                     isfinite(motor->position) && isfinite(motor->torque);
        uint8_t *out = payload + 40U + 12U * i;
        HostProtocol_WriteFloat(out, valid ? motor->position : NAN);
        HostProtocol_WriteFloat(out + 4, valid ? motor->torque : NAN);
        HostProtocol_WriteU16(out + 8, age > UINT16_MAX ? UINT16_MAX : (uint16_t)age);
        out[10] = motor->error_code; out[11] = valid ? 1U : 0U;
        if (valid && age <= ROBOT_RL_FEEDBACK_TIMEOUT_MS && motor->error_code == 1U) {
            mask |= (uint16_t)(1U << i);
        }
    }
    payload[HOST_FEEDBACK_BASE_PAYLOAD_SIZE] = (payload[39] & 0x20U) ? control->claw_states : 0U;
    return mask;
}

static void PackCompactFeedback(uint8_t payload[HOST_FEEDBACK_PAYLOAD_SIZE])
{
    payload[1] = (payload[1] & 0x1FU) | ((payload[2] & 3U) << 5) |
                 (payload[3] == 1U ? 0x80U : 0U);
    /* Preserve timing, session and adoption fields. Skip the standalone mode,
     * remote state, target status, command age and link rejection. */
    memmove(payload + 2, payload + 4, 27U);
    memmove(payload + 29, payload + 32, 4U);
    /* Preserve claw flags, the 108 motor bytes and the last claw-state byte. */
    memmove(payload + 33, payload + 39, 110U);
}

void HostLink_SendHeartbeatReply(HostLink_t *link, uint32_t now)
{
    uint8_t payload[16], frame[16U + HOST_PROTOCOL_OVERHEAD];
    uint8_t command;
    uint16_t sequence, length;
    bool session_reply = link->session_reply_pending;
    if (session_reply) {
        payload[0] = HOST_SCHEMA_VERSION; payload[1] = link->session_valid ? 1U : 0U;
        payload[2] = link->control_ready ? (uint8_t)link->control.mode : UINT8_MAX;
        payload[3] = link->control_ready ? link->control.remote_online : UINT8_MAX;
        HostProtocol_WriteU32(payload + 4, link->session_id);
        HostProtocol_WriteU32(payload + 8, link->control_ready ? link->control.control_epoch : 0U);
        HostProtocol_WriteU32(payload + 12, now);
        command = HOST_CMD_SESSION_REPLY; sequence = link->session_reply_sequence; length = 16;
    } else if (link->heartbeat_pending) {
        HostProtocol_WriteU32(payload, now);
        command = HOST_CMD_HEARTBEAT_REPLY; sequence = link->heartbeat_sequence; length = 4;
    } else { return; }
    size_t size = HostProtocol_Encode(command, sequence, payload, length, frame, sizeof(frame));
    uart_status_t result = uart_port_send(link->uart, frame, size, now);
    if (result == UART_OK) {
        if (session_reply) { link->session_reply_pending = false; }
        else { link->heartbeat_pending = false; link->stats.heartbeat_replies++; }
    } else if (result != UART_BUSY) { link->stats.tx_failures++; }
}

uart_status_t HostLink_SendFeedback(HostLink_t *link, const MotorFeedback_t *feedback,
                                    const RobotControlStatus_t *control, uint32_t now)
{
    uint8_t payload[HOST_FEEDBACK_PAYLOAD_SIZE], frame[HOST_FEEDBACK_PAYLOAD_SIZE + HOST_PROTOCOL_OVERHEAD];
    uint16_t mask = BuildFeedbackPayload(link, feedback, control, payload, now);
    size_t payload_size = (payload[39] & 0x20U) ? sizeof(payload) : HOST_FEEDBACK_BASE_PAYLOAD_SIZE;
    if (payload_size == HOST_FEEDBACK_PAYLOAD_SIZE && link->compact_feedback &&
        link->stats.feedback_sent % HOST_FEEDBACK_DIAGNOSTIC_INTERVAL != 0U) {
        PackCompactFeedback(payload);
        payload_size = HOST_FEEDBACK_COMPACT_SIZE;
    }
    size_t size = HostProtocol_Encode(HOST_CMD_FEEDBACK, link->feedback_sequence,
                                     payload, payload_size, frame, sizeof(frame));
    uart_status_t result = uart_port_send(link->uart, frame, size, now);
    if (result == UART_OK) {
        link->feedback_sequence++; link->stats.feedback_sent++;
        if (feedback != NULL && control != NULL && now - control->publish_time_ms <= 100U) {
            link->history[link->history_written % HOST_REFERENCE_HISTORY] = (HostReference_t){
                .sequence = feedback->sequence, .sample_time_ms = feedback->publish_time_ms,
                .control_epoch = control->control_epoch, .valid_mask = mask
            };
            link->history_written++;
        }
    } else if (result != UART_BUSY) { link->stats.tx_failures++; }
    return result;
}

void HostLink_Expire(HostLink_t *link, uint32_t now_ms)
{
    link->receive_time_ms = now_ms;
    if (link->session_valid && now_ms - link->last_session_ms > HOST_SESSION_TIMEOUT_MS) {
        link->session_valid = false; AdvanceSession(link);
    }
    HostProtocol_Expire(&link->parser, now_ms, HandleFrame, link);
}

void HostLink_Feed(HostLink_t *link, const uint8_t *data, size_t size, uint32_t now_ms)
{
    HostLink_Expire(link, now_ms);
    HostProtocol_Feed(&link->parser, data, size, now_ms, HandleFrame, link);
}

bool HostLink_TakeObservedTarget(HostLink_t *link, RLCommand_t *target)
{
    if (!link->target_updated || target == NULL) { return false; }
    *target = link->observed_target; link->target_updated = false; return true;
}

bool HostLink_TakeCommand(HostLink_t *link, RLCommand_t *target)
{
    if (!link->command_updated || target == NULL) { return false; }
    *target = link->command; link->command_updated = false; link->stats.queued_targets++; return true;
}

void HostLink_GetStats(const HostLink_t *link, HostLinkStats_t *stats)
{
    *stats = link->stats;
    stats->valid_frames = link->parser.frames; stats->crc_errors = link->parser.crc_errors;
    stats->format_errors = link->parser.format_errors; stats->partial_timeouts = link->parser.partial_timeouts;
}
