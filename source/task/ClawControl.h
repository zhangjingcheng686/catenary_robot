#ifndef CLAW_CONTROL_H
#define CLAW_CONTROL_H

#include <stdbool.h>
#include "robot_messages.h"

typedef enum {
    CLAW_REQUEST_OPEN = -1,
    CLAW_REQUEST_STOP,
    CLAW_REQUEST_CLOSE
} ClawRequest_t;

typedef enum {
    CLAW_IDLE = 0,
    CLAW_STARTING,
    CLAW_RUNNING,
    CLAW_STOPPED
} ClawPhase_t;

typedef struct {
    ClawPhase_t phase;
    TargetCheckStatus_t stop_status;
    bool clamped;
    bool opened;
    int direction;
    uint32_t start_ms;
    uint32_t last_sample_ms;
    uint32_t window_start_ms;
    float last_angle;
    float window_angle;
    float min_angle;
    float max_angle;
} ClawControlState_t;

ClawFeedbackState_t ClawControl_GetFeedbackState(const ClawControlState_t *claw);
void ClawControl_Stop(ClawControlState_t *claw, TargetCheckStatus_t status);
float ClawControl_Update(ClawControlState_t *claw, const MotorFeedbackItem_t *feedback,
                         int direction, uint32_t now);

#endif
