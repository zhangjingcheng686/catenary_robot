#ifndef RL_CONTROL_H
#define RL_CONTROL_H

#include "MotorControl.h"

/* Single control-task owner. Session notification is a lock-free atomic word. */
void RLControl_Reset(void);
uint32_t RLControl_GetEpoch(void);
void RLControl_SetHostSession(uint32_t generation);
void RLControl_GetReport(RLControlReport_t *report);
TargetCheckStatus_t RLControl_GetStatus(uint8_t *rejected_motor);
uint8_t RLControl_GetClawClampedMask(void);
uint8_t RLControl_GetClawStates(void);
void RLControl_Update(const MotorFeedback_t *feedback,
                      MotorCommand_t commands[TOTAL_MOTOR_COUNT]);

#endif /* RL_CONTROL_H */
