/**
 * @file RLControl.c
 * @brief 校验上位机 RL 目标并生成本周期的电机指令。
 */

#include "RLControl.h"
#include "cmsis_os2.h"
#include "main.h"
#include "TeachControl.h"
#include "ScrewControl.h"
#include "ClawControl.h"
#include <stdatomic.h>
#include <stddef.h>
#include <math.h>

#define DEG_TO_RAD (3.1415926f / 180.0f)
/* Use the float32 representation of pi, as used by the host wire format. */
#define RL_WRIST_TARGET_MAX_RAD 3.14159265358979323846f

/* Host communication writes one atomic generation; all other state has one control-task owner. */
static atomic_uint host_session_generation;
static uint32_t control_epoch = 1U;
static uint32_t mode_entry_ms;
static uint32_t report_session_generation;
static RLCommand_t current_target;
static RLControlReport_t report = {.reason = RL_REASON_WAIT, .rejected_motor = UINT8_MAX};
static bool have_target, holding;
static uint16_t hold_mask;
static float hold_positions[TOTAL_MOTOR_COUNT];
static TargetCheckStatus_t target_status = TARGET_STATUS_WAIT;
static ClawControlState_t rl_claws[2];
static const uint8_t rl_claw_indexes[2] = {
    LEFT_CLAW_MOTOR_INDEX, LEFT_ARM_MOTOR_COUNT + RIGHT_CLAW_MOTOR_INDEX
};
extern osMessageQueueId_t RLCommandQueueHandle;

void RLControl_SetHostSession(uint32_t generation)
{
    atomic_store(&host_session_generation, generation);
}

uint32_t RLControl_GetEpoch(void) { return control_epoch; }

void RLControl_GetReport(RLControlReport_t *output) { *output = report; }

TargetCheckStatus_t RLControl_GetStatus(uint8_t *rejected_motor)
{
    if (rejected_motor != NULL) { *rejected_motor = report.rejected_motor; }
    return target_status;
}

uint8_t RLControl_GetClawClampedMask(void)
{
    return (uint8_t)rl_claws[0].clamped | ((uint8_t)rl_claws[1].clamped << 1);
}

uint8_t RLControl_GetClawStates(void)
{
    return (uint8_t)ClawControl_GetFeedbackState(&rl_claws[0]) |
           ((uint8_t)ClawControl_GetFeedbackState(&rl_claws[1]) << 3);
}

static void InterruptRLClaws(void)
{
    for (unsigned int side = 0; side < 2U; side++) {
        ClawControlState_t *claw = &rl_claws[side];
        if (claw->phase != CLAW_IDLE || claw->clamped || claw->opened) {
            ClawControl_Stop(claw, TARGET_STATUS_EXPIRED);
        }
    }
}

void RLControl_Reset(void)
{
    ScrewControl_ResetRLMonitoring();
    rl_claws[0] = rl_claws[1] = (ClawControlState_t){0};
    if (++control_epoch == 0U) { ++control_epoch; }
    mode_entry_ms = HAL_GetTick();
    have_target = holding = false;
    hold_mask = 0;
    current_target = (RLCommand_t){0};
    report_session_generation = 0;
    report = (RLControlReport_t){.reason = RL_REASON_WAIT, .rejected_motor = UINT8_MAX};
    target_status = TARGET_STATUS_WAIT;
}

static bool IsJoint(unsigned int i)
{
    return i == 0U || i == 1U || i == 4U || i == 5U || i == 6U;
}

static bool FreshFeedback(const MotorFeedbackItem_t *item, uint32_t now)
{
    return item->valid && item->error_code == 1U && isfinite(item->position) &&
           isfinite(item->torque) && now - item->last_receive_time_ms <= ROBOT_RL_FEEDBACK_TIMEOUT_MS;
}

static RLRejectReason_t CheckTarget(const RLCommand_t *target, uint32_t now)
{
    if (target->session_generation == 0U || target->session_id == 0U ||
        target->session_generation != atomic_load(&host_session_generation)) { return RL_REASON_SESSION; }
    if (target->control_epoch != control_epoch) { return RL_REASON_MODE; }
    if (now - target->receive_time_ms > ROBOT_TARGET_TIMEOUT_MS) { return RL_REASON_EXPIRED; }
    if (now - target->reference_time_ms > ROBOT_REFERENCE_TIMEOUT_MS ||
        (uint32_t)(target->reference_time_ms - mode_entry_ms) >= 0x80000000U) { return RL_REASON_REFERENCE; }
    for (unsigned int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
        const MotorTarget_t *value = &target->motor[i];
        float scalar = IsJoint(i) ? value->position : value->torque_ff;
        if (!isfinite(scalar)) { report.rejected_motor = (uint8_t)i; return RL_REASON_INVALID; }
        if (i == rl_claw_indexes[0] || i == rl_claw_indexes[1]) {
            if (scalar != CLAW_REQUEST_STOP && scalar != CLAW_REQUEST_OPEN &&
                scalar != CLAW_REQUEST_CLOSE) {
                report.rejected_motor = (uint8_t)i;
                return RL_REASON_LIMIT;
            }
            continue;
        }
        float minimum, maximum;
        if (IsJoint(i)) {
            bool special = i == 1U || i == 6U;
            minimum = special ? -RL_WRIST_TARGET_MAX_RAD : NORMAL_JOINT_TARGET_MIN_DEG * DEG_TO_RAD;
            maximum = special ? RL_WRIST_TARGET_MAX_RAD : NORMAL_JOINT_TARGET_MAX_DEG * DEG_TO_RAD;
        } else {
            maximum = SCREW_WORK_TORQUE_NM;
            minimum = -maximum;
        }
        if (scalar < minimum || scalar > maximum) { report.rejected_motor = (uint8_t)i; return RL_REASON_LIMIT; }
    }
    return RL_REASON_NONE;
}

static void HoldAndClearTools(const MotorFeedback_t *feedback,
                              MotorCommand_t commands[TOTAL_MOTOR_COUNT], uint32_t now)
{
    if (!holding) {
        hold_mask = 0;
        holding = true;
    }
    for (unsigned int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
        if (!IsJoint(i)) {
            commands[i] = (MotorCommand_t){.mode = MOTOR_COMMAND_MIT, .enabled = 1};
            continue;
        }
        if ((hold_mask & (1U << i)) == 0U && FreshFeedback(&feedback->motor[i], now)) {
            hold_positions[i] = feedback->motor[i].position;
            hold_mask |= (uint16_t)(1U << i);
        }
        commands[i] = (MotorCommand_t){.mode = MOTOR_COMMAND_POSITION_SPEED,
                                      .enabled = (hold_mask & (1U << i)) != 0U};
        if (commands[i].enabled) {
            commands[i].target.position = hold_positions[i];
            commands[i].target.velocity = DEMO_FOLLOW_VELOCITY;
        }
    }
    InterruptRLClaws();
    ScrewControl_ProtectRL(feedback, commands);
}

void RLControl_Update(const MotorFeedback_t *feedback,
                      MotorCommand_t commands[TOTAL_MOTOR_COUNT])
{
    uint32_t now = HAL_GetTick();
    RLCommand_t incoming;
    uint32_t session = atomic_load(&host_session_generation);
    if (session != report_session_generation) {
        InterruptRLClaws();
        report.have_received = report.have_applied = 0;
        report.session_id = 0;
        report_session_generation = session;
    }
    report.rejected_motor = UINT8_MAX;
    RLRejectReason_t reason = RL_REASON_WAIT;
    if (osMessageQueueGet(RLCommandQueueHandle, &incoming, NULL, 0) == osOK) {
        report.have_received = 1;
        report.received_sequence = (uint16_t)incoming.sequence;
        report.session_id = incoming.session_id;
        report.generated_time_ms = incoming.generated_time_ms;
        report.receive_time_ms = incoming.receive_time_ms;
        reason = CheckTarget(&incoming, now);
        have_target = reason == RL_REASON_NONE;
        if (have_target) { current_target = incoming; }
    } else if (have_target) { reason = CheckTarget(&current_target, now); }
    else { reason = (RLRejectReason_t)report.reason; }
    if (have_target && reason == RL_REASON_NONE) {
        for (unsigned int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
            if (!FreshFeedback(&feedback->motor[i], now)) {
                reason = RL_REASON_FEEDBACK; report.rejected_motor = (uint8_t)i; break;
            }
        }
    }
    if (!have_target || reason != RL_REASON_NONE) {
        have_target = false;
        report.reason = (uint8_t)reason;
        target_status = reason == RL_REASON_WAIT ? TARGET_STATUS_WAIT :
                        reason == RL_REASON_LIMIT ? TARGET_STATUS_LIMIT :
                        reason == RL_REASON_EXPIRED || reason == RL_REASON_REFERENCE ?
                        TARGET_STATUS_EXPIRED : TARGET_STATUS_INVALID;
        HoldAndClearTools(feedback, commands, now);
        return;
    }
    holding = false;
    for (unsigned int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
        commands[i] = (MotorCommand_t){.mode = IsJoint(i) ? MOTOR_COMMAND_POSITION_SPEED : MOTOR_COMMAND_MIT,
                                      .enabled = 1};
        if (IsJoint(i)) {
            commands[i].target.position = current_target.motor[i].position;
            commands[i].target.velocity = DEMO_FOLLOW_VELOCITY;
        } else { commands[i].target.torque_ff = current_target.motor[i].torque_ff; }
    }
    ScrewControl_ProtectRL(feedback, commands);
    for (unsigned int side = 0; side < 2U; side++) {
        uint8_t index = rl_claw_indexes[side];
        int direction = (int)current_target.motor[index].torque_ff;
        ClawControlState_t *claw = &rl_claws[side];
        commands[index].target.torque_ff =
            ClawControl_Update(claw, &feedback->motor[index], direction, now);
        if (claw->phase == CLAW_STOPPED && claw->stop_status != TARGET_STATUS_ACTIVE &&
            report.rejected_motor == UINT8_MAX) {
            report.rejected_motor = index;
        }
    }
    report.applied_sequence = (uint16_t)current_target.sequence;
    report.have_applied = 1;
    bool tool_locked = report.rejected_motor != UINT8_MAX ||
                       ScrewControl_GetRLStatus(0) == SCREW_STATUS_STALL_LOCK ||
                       ScrewControl_GetRLStatus(0) == SCREW_STATUS_TORQUE_LOCK ||
                       ScrewControl_GetRLStatus(1) == SCREW_STATUS_STALL_LOCK ||
                       ScrewControl_GetRLStatus(1) == SCREW_STATUS_TORQUE_LOCK;
    report.reason = tool_locked ? RL_REASON_TOOL_LOCK : RL_REASON_NONE;
    target_status = TARGET_STATUS_ACTIVE;
}
