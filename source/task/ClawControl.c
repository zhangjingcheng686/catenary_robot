#include "ClawControl.h"
#include <math.h>

#define CLAW_START_TORQUE_NM        8.0f
#define CLAW_RUN_TORQUE_NM          6.0f
#define CLAW_PROTECT_TORQUE_NM     10.0f
#define CLAW_POSITION_PERIOD_RAD   25.0f  /* DM4340 反馈范围为 -12.5 至 12.5 rad */
#define CLAW_MOTION_RAD              0.01f
#define CLAW_FEEDBACK_TIMEOUT_MS   100U
#define CLAW_START_TIMEOUT_MS      500U
#define CLAW_STILL_TIME_MS         300U
#define CLAW_ACTION_TIMEOUT_MS   30000U

void ClawControl_Stop(ClawControlState_t *claw, TargetCheckStatus_t status)
{
    claw->phase = CLAW_STOPPED;
    claw->stop_status = status;
    claw->clamped = status == TARGET_STATUS_ACTIVE && claw->direction > 0;
    claw->opened = status == TARGET_STATUS_ACTIVE && claw->direction < 0;
}

ClawFeedbackState_t ClawControl_GetFeedbackState(const ClawControlState_t *claw)
{
    if (claw->clamped) { return CLAW_FEEDBACK_CLOSED; }
    if (claw->opened) { return CLAW_FEEDBACK_OPEN; }
    if (claw->phase == CLAW_STOPPED) { return CLAW_FEEDBACK_FAULT; }
    if (claw->phase == CLAW_STARTING || claw->phase == CLAW_RUNNING) {
        return claw->direction > 0 ? CLAW_FEEDBACK_CLOSING : CLAW_FEEDBACK_OPENING;
    }
    return CLAW_FEEDBACK_UNKNOWN;
}

static void ResetClawWindow(ClawControlState_t *claw)
{
    claw->window_start_ms = claw->last_sample_ms;
    claw->window_angle = 0.0f;
    claw->min_angle = 0.0f;
    claw->max_angle = 0.0f;
}

static void TrackClawMotion(ClawControlState_t *claw, const MotorFeedbackItem_t *feedback)
{
    if (feedback->last_receive_time_ms == claw->last_sample_ms) {
        return;
    }
    if (feedback->last_receive_time_ms - claw->last_sample_ms > CLAW_FEEDBACK_TIMEOUT_MS) {
        ClawControl_Stop(claw, TARGET_STATUS_EXPIRED);
        return;
    }

    claw->window_angle += remainderf(feedback->position - claw->last_angle,
                                     CLAW_POSITION_PERIOD_RAD);
    claw->last_angle = feedback->position;
    claw->last_sample_ms = feedback->last_receive_time_ms;
    if (claw->phase == CLAW_STARTING) {
        if (claw->direction * claw->window_angle >= CLAW_MOTION_RAD) {
            claw->phase = CLAW_RUNNING;
            ResetClawWindow(claw);
        }
        return;
    }

    claw->min_angle = fminf(claw->min_angle, claw->window_angle);
    claw->max_angle = fmaxf(claw->max_angle, claw->window_angle);
    if (claw->max_angle - claw->min_angle >= CLAW_MOTION_RAD) {
        ResetClawWindow(claw);
    } else if (claw->last_sample_ms - claw->window_start_ms >= CLAW_STILL_TIME_MS) {
        ClawControl_Stop(claw, TARGET_STATUS_ACTIVE);
    }
}

float ClawControl_Update(ClawControlState_t *claw, const MotorFeedbackItem_t *feedback,
                         int direction, uint32_t now)
{
    bool feedback_valid = feedback->valid && feedback->error_code == 1U &&
                          isfinite(feedback->position) && isfinite(feedback->torque);
    bool feedback_fresh = now - feedback->last_receive_time_ms <= CLAW_FEEDBACK_TIMEOUT_MS;
    if (direction == 0) {
        bool usable = feedback_valid && feedback_fresh;
        *claw = (ClawControlState_t){.clamped = claw->clamped && usable,
                                   .opened = claw->opened && usable};
        return 0.0f;
    }
    if (claw->phase == CLAW_STOPPED &&
        (claw->stop_status != TARGET_STATUS_ACTIVE || (feedback_valid && feedback_fresh))) {
        return 0.0f;
    }

    if (!feedback_valid) {
        ClawControl_Stop(claw, TARGET_STATUS_INVALID);
    } else if (!feedback_fresh ||
               (claw->phase != CLAW_IDLE && now - claw->start_ms >= CLAW_ACTION_TIMEOUT_MS)) {
        ClawControl_Stop(claw, TARGET_STATUS_EXPIRED);
    } else if (claw->direction != 0 && direction != claw->direction) {
        /* 换向须先归零，到位或保护后也须归零才能重启。 */
        ClawControl_Stop(claw, TARGET_STATUS_INVALID);
    } else if (fabsf(feedback->torque) >= CLAW_PROTECT_TORQUE_NM) {
        ClawControl_Stop(claw, TARGET_STATUS_LIMIT);
    } else if (claw->phase == CLAW_IDLE) {
        if ((direction > 0 && claw->clamped) || (direction < 0 && claw->opened)) {
            return 0.0f;
        }
        *claw = (ClawControlState_t){.phase = CLAW_STARTING, .direction = direction,
                                   .start_ms = now, .last_sample_ms = feedback->last_receive_time_ms,
                                   .last_angle = feedback->position};
    } else {
        TrackClawMotion(claw, feedback);
        if (claw->phase == CLAW_STARTING && now - claw->start_ms >= CLAW_START_TIMEOUT_MS) {
            ClawControl_Stop(claw, TARGET_STATUS_EXPIRED);
        }
    }

    if (claw->phase == CLAW_STARTING) {
        return direction * CLAW_START_TORQUE_NM;
    }
    if (claw->phase == CLAW_RUNNING) {
        return direction * CLAW_RUN_TORQUE_NM;
    }
    return 0.0f;
}
