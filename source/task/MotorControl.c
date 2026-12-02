#include "MotorControl.h"
#include "MotorFeedback.h"
#include "TeachControl.h"
#include "ScrewControl.h"
#include "RLControl.h"
#include "zigbee.h"
#include "DBusSys.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>
#include <stdatomic.h>

_Static_assert(TOTAL_MOTOR_COUNT == ROBOT_MOTOR_COUNT, "Motor count mismatch");

static volatile RobotMode_t requested_mode = ROBOT_MODE_IDLE;
static RobotMode_t active_mode = ROBOT_MODE_IDLE;
static MotorCommand_t motor_commands[TOTAL_MOTOR_COUNT];

/* 只有控制任务写；读者最多重试三次，不使用锁、额外队列或临界区。
 * 三个原子字组成带版本的快照，避免 LCD 被抢占后拼接两个周期的数据。 */
_Static_assert(ATOMIC_INT_LOCK_FREE == 2 && sizeof(unsigned int) == sizeof(uint32_t),
               "Control status requires lock-free 32-bit atomics");
static atomic_uint status_version;
static atomic_uint status_word;
static atomic_uint status_time_ms;
static atomic_uint status_detail[6];
volatile MotorControlTiming_t motor_control_timing = {0};

bool MotorControl_GetStatus(RobotControlStatus_t *status)
{
    if (status == NULL) {
        return false;
    }
    for (unsigned int attempt = 0; attempt < 3U; attempt++) {
        uint32_t before = atomic_load(&status_version);
        if ((before & 1U) != 0U) {
            continue;
        }
        uint32_t word = atomic_load(&status_word);
        uint32_t timestamp = atomic_load(&status_time_ms);
        uint32_t detail[6];
        for (unsigned int i = 0; i < 6U; i++) { detail[i] = atomic_load(&status_detail[i]); }
        if (before != atomic_load(&status_version)) {
            continue;
        }
        if ((word & (1UL << 31)) == 0U) {
            return false;
        }
        *status = (RobotControlStatus_t){
            .publish_time_ms = timestamp,
            .mode = word & 3U,
            .remote_online = (word >> 2) & 1U,
            .teach_online = (word >> 3) & 1U,
            .target_status = (TargetCheckStatus_t)((word >> 4) & 7U),
            .target_rejected_motor = ((word >> 7) & 15U) == 15U ?
                                    UINT8_MAX : (uint8_t)((word >> 7) & 15U),
            .screw = {(ScrewControlStatus_t)((word >> 11) & 15U),
                      (ScrewControlStatus_t)((word >> 15) & 15U)},
            .teach_seen = (word >> 19) & 1U,
            .claw_clamped_mask = (uint8_t)((word >> 20) & 3U),
            .claw_states = (uint8_t)((word >> 22) & 63U),
            .control_epoch = detail[0],
            .rl = {.session_id = detail[1], .generated_time_ms = detail[2],
                   .receive_time_ms = detail[3], .received_sequence = (uint16_t)detail[4],
                   .applied_sequence = (uint16_t)(detail[4] >> 16),
                   .have_received = detail[5] & 1U, .have_applied = (detail[5] >> 1) & 1U,
                   .reason = (uint8_t)(detail[5] >> 8), .rejected_motor = (uint8_t)(detail[5] >> 16)}
        };
        return true;
    }
    return false;
}

static void PublishControlStatus(void)
{
    static uint8_t teach_seen;
    uint32_t now = HAL_GetTick();
    uint8_t teach_online = Remote_Data_Valid &&
                          now - Zigbee_Last_Update_Time <= ZIGBEE_TARGET_TIMEOUT_MS;
    teach_seen |= teach_online;
    uint8_t rejected = UINT8_MAX;
    TargetCheckStatus_t target = TARGET_STATUS_INACTIVE;
    uint8_t claw_clamped_mask = 0;
    uint8_t claw_states = 0;
    if (active_mode == ROBOT_MODE_TEACH) {
        target = TeachControl_GetStatus(&rejected);
    } else if (active_mode == ROBOT_MODE_RL) {
        /* RL 指令尚未接入。未来在这里发布 RL 输入校验结果，不能复用示教状态。 */
        target = TARGET_STATUS_WAIT;
        claw_clamped_mask = RLControl_GetClawClampedMask();
        claw_states = RLControl_GetClawStates();
    }
    ScrewControlStatus_t left = active_mode == ROBOT_MODE_RL ?
                               ScrewControl_GetRLStatus(0) : ScrewControl_GetStatus(0);
    ScrewControlStatus_t right = active_mode == ROBOT_MODE_RL ?
                                ScrewControl_GetRLStatus(1) : ScrewControl_GetStatus(1);
    uint32_t word = (1UL << 31) | (uint32_t)active_mode |
                    ((uint32_t)(remoter.online != 0U) << 2) |
                    ((uint32_t)teach_online << 3) | ((uint32_t)target << 4) |
                    ((uint32_t)(rejected == UINT8_MAX ? 15U : rejected) << 7) |
                    ((uint32_t)left << 11) | ((uint32_t)right << 15) |
                    ((uint32_t)teach_seen << 19) | ((uint32_t)claw_clamped_mask << 20) |
                    ((uint32_t)claw_states << 22);
    RLControlReport_t report;
    RLControl_GetReport(&report);
    uint32_t detail[6] = {RLControl_GetEpoch(), report.session_id,
        report.generated_time_ms, report.receive_time_ms,
        (uint32_t)report.received_sequence | ((uint32_t)report.applied_sequence << 16),
        (uint32_t)report.have_received | ((uint32_t)report.have_applied << 1) |
        ((uint32_t)report.reason << 8) | ((uint32_t)report.rejected_motor << 16)};
    uint32_t version = atomic_load(&status_version);
    atomic_store(&status_version, version + 1U);
    atomic_store(&status_word, word);
    atomic_store(&status_time_ms, now);
    for (unsigned int i = 0; i < 6U; i++) { atomic_store(&status_detail[i], detail[i]); }
    atomic_store(&status_version, version + 2U);
}

extern osMessageQueueId_t TeachTargetQueueHandle;

ArmMotors_Info_t Switch_Motors; 
float Motor_TargetAngles[CONTROLLED_MOTOR_COUNT];

const uint16_t left_arm_ids[LEFT_ARM_MOTOR_COUNT] = {0x01, 0x02, 0x03, 0x04};
const uint16_t right_arm_ids[RIGHT_ARM_MOTOR_COUNT] = {0x01, 0x02, 0x03, 0x04, 0x05};

const can_port_t motor_ports[TOTAL_MOTOR_COUNT] = {
    CAN1_PORT, CAN1_PORT, CAN1_PORT, CAN1_PORT,
    CAN2_PORT, CAN2_PORT, CAN2_PORT, CAN2_PORT, CAN2_PORT
};

const float init_angles[TOTAL_MOTOR_COUNT] = {
    90.0f, -90.0f, 0.0f, 0.0f,
    0.0f, 90.0f, 90.0f, 0.0f, 0.0f
};

static void Motors_InitAll(void)
{
    float velocity = 8.0f;

    for (int i = 0; i < LEFT_CONTROLLED_MOTOR_COUNT; i++) {
        Motor_TargetAngles[i] = init_angles[i];
    }
    for (int i = 0; i < RIGHT_CONTROLLED_MOTOR_COUNT; i++) {
        Motor_TargetAngles[i + LEFT_CONTROLLED_MOTOR_COUNT] =
            init_angles[i + LEFT_ARM_MOTOR_COUNT];
    }

    osDelay(100);  

    for (int i = 0; i < LEFT_ARM_MOTOR_COUNT; i++) {
        uint32_t control_mode = POS_MODE;
        if (i == LEFT_CLAW_MOTOR_INDEX) {
            control_mode = MIT_MODE;
        } else if (i == LEFT_SCREW_MOTOR_INDEX) {
            control_mode = MIT_MODE;
        }
        uint32_t can_id = left_arm_ids[i] + control_mode;
        uint32_t msg_id = 0x11U + (uint32_t)i; /* 电机端 Master ID：0x11..0x14。 */
        can_port_t port = motor_ports[i];

        Switch_Motors.left_arm_motors[i] = pvPortMalloc(sizeof(DM_motor_t));
        if (Switch_Motors.left_arm_motors[i] == NULL) {
            continue;
        }
        memset(Switch_Motors.left_arm_motors[i], 0, sizeof(DM_motor_t));
        
        if (i == 0) {
            Motor_DM6248_sign(Switch_Motors.left_arm_motors[i], can_id, msg_id, port); 
        } else if (i == 1) {
            Motor_DM4340_sign(Switch_Motors.left_arm_motors[i], can_id, msg_id, port); 
        } else if (i == 2) {
            Motor_DM4340_sign(Switch_Motors.left_arm_motors[i], can_id, msg_id, port);
        } else if (i == 3) {
            Motor_DM4340_sign(Switch_Motors.left_arm_motors[i], can_id, msg_id, port);
        }

        Motor_DM_Enable(Switch_Motors.left_arm_motors[i]);
        osDelay(10);  

        float raw_target_rad = init_angles[i] * (3.1415926f / 180.0f);

        if (i == LEFT_CLAW_MOTOR_INDEX) {
            MIT_CtrlMotorDM(Switch_Motors.left_arm_motors[i],
                            0.0f, 0.0f, KP_GAIN, KD_GAIN, 0.0f);
        } else if (i == LEFT_SCREW_MOTOR_INDEX) {
            MIT_CtrlMotorDM(Switch_Motors.left_arm_motors[i],
                            0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        } else {
            PosSpeed_CtrlMotorDM(Switch_Motors.left_arm_motors[i], raw_target_rad, velocity);
        }
        osDelay(10);
    }

    for (int i = 0; i < RIGHT_ARM_MOTOR_COUNT; i++) {
        uint32_t control_mode = POS_MODE;
        if (i == RIGHT_CLAW_MOTOR_INDEX) {
            control_mode = MIT_MODE;
        } else if (i == RIGHT_SCREW_MOTOR_INDEX) {
            control_mode = MIT_MODE;
        }
        uint32_t can_id = right_arm_ids[i] + control_mode;
        uint32_t msg_id = 0x11U + (uint32_t)i; /* 电机端 Master ID：0x11..0x15。 */
        can_port_t port = motor_ports[i + LEFT_ARM_MOTOR_COUNT];

        Switch_Motors.right_arm_motors[i] = pvPortMalloc(sizeof(DM_motor_t));
        if (Switch_Motors.right_arm_motors[i] == NULL) {
            continue;
        }
        memset(Switch_Motors.right_arm_motors[i], 0, sizeof(DM_motor_t));

        if (i == 0) {
            Motor_DM6248_sign(Switch_Motors.right_arm_motors[i], can_id, msg_id, port);
        } else if (i == 1) {
            Motor_DM6248_sign(Switch_Motors.right_arm_motors[i], can_id, msg_id, port); 
        } else if (i == 2) {
            Motor_DM4340_sign(Switch_Motors.right_arm_motors[i], can_id, msg_id, port); 
        } else if (i == 3) {
            Motor_DM4340_sign(Switch_Motors.right_arm_motors[i], can_id, msg_id, port);
        } else if (i == 4) {
            Motor_DM4340_sign(Switch_Motors.right_arm_motors[i], can_id, msg_id, port);
        }

        Motor_DM_Enable(Switch_Motors.right_arm_motors[i]);
        osDelay(10); 

        float raw_target_rad = init_angles[i + LEFT_ARM_MOTOR_COUNT] * (3.1415926f / 180.0f);

        if (i == RIGHT_CLAW_MOTOR_INDEX) {
            MIT_CtrlMotorDM(Switch_Motors.right_arm_motors[i],
                            0.0f, 0.0f, KP_GAIN, KD_GAIN, 0.0f);
        } else if (i == RIGHT_SCREW_MOTOR_INDEX) {
            MIT_CtrlMotorDM(Switch_Motors.right_arm_motors[i],
                            0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        } else {
            PosSpeed_CtrlMotorDM(Switch_Motors.right_arm_motors[i], raw_target_rad, velocity);
        }
        osDelay(10);
    }
}


/* 按九电机顺序建立初始目标，两个拧螺丝电机使用 MIT 零力矩。 */
static void BuildInitialTargets(void)
{
    for (int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
        MotorCommand_t *command = &motor_commands[i];
        *command = (MotorCommand_t){.mode = MOTOR_COMMAND_POSITION_SPEED, .enabled = 1};
        command->target.position = init_angles[i] * (3.1415926f / 180.0f);
        command->target.velocity = 8.0f;
        if (i == LEFT_CLAW_MOTOR_INDEX ||
            i == LEFT_ARM_MOTOR_COUNT + RIGHT_CLAW_MOTOR_INDEX) {
            command->mode = MOTOR_COMMAND_MIT;
            command->target = (MotorTarget_t){.kp = KP_GAIN, .kd = KD_GAIN};
        } else if (i == LEFT_SCREW_MOTOR_INDEX ||
                   i == LEFT_ARM_MOTOR_COUNT + RIGHT_SCREW_MOTOR_INDEX) {
            command->mode = MOTOR_COMMAND_MIT;
            command->target = (MotorTarget_t){0};
        }
    }
    for (int i = 0; i < LEFT_CONTROLLED_MOTOR_COUNT; i++) {
        Motor_TargetAngles[i] = init_angles[i];
    }
    for (int i = 0; i < RIGHT_CONTROLLED_MOTOR_COUNT; i++) {
        Motor_TargetAngles[LEFT_CONTROLLED_MOTOR_COUNT + i] =
            init_angles[LEFT_ARM_MOTOR_COUNT + i];
    }
}

/* 模式切换时先清除工具输出；普通关节用最新有效反馈建立保持目标。 */
static void PrepareModeEntry(const MotorFeedback_t *feedback)
{
    for (int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
        MotorCommand_t *command = &motor_commands[i];
        command->target = (MotorTarget_t){0};
        if (command->mode == MOTOR_COMMAND_POSITION_SPEED) {
            command->enabled = feedback->motor[i].valid &&
                               isfinite(feedback->motor[i].position);
            if (command->enabled) {
                command->target.position = feedback->motor[i].position;
                command->target.velocity = DEMO_FOLLOW_VELOCITY;
            }
        } else {
            command->enabled = 1;
        }
    }
}

/* 进入模式时缺少角度的关节，等有效反馈到达后再建立保持目标。 */
static void PreparePendingJointHolds(const MotorFeedback_t *feedback)
{
    for (int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
        MotorCommand_t *command = &motor_commands[i];
        if (command->mode == MOTOR_COMMAND_POSITION_SPEED && !command->enabled &&
            feedback->motor[i].valid && isfinite(feedback->motor[i].position)) {
            command->target.position = feedback->motor[i].position;
            command->target.velocity = DEMO_FOLLOW_VELOCITY;
            command->enabled = 1;
        }
    }
}

/* 运行期间所有电机控制帧仅从此处发送。初始化也由同一个任务完成。 */
static void SendMotorCommands(void)
{
    for (int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
        DM_motor_t *motor = i < LEFT_ARM_MOTOR_COUNT ?
            Switch_Motors.left_arm_motors[i] :
            Switch_Motors.right_arm_motors[i - LEFT_ARM_MOTOR_COUNT];
        const MotorCommand_t *command = &motor_commands[i];
        const MotorTarget_t *target = &command->target;
        if (motor == NULL || !command->enabled) {
            continue;
        }
        switch (command->mode) {
            case MOTOR_COMMAND_POSITION_SPEED:
                PosSpeed_CtrlMotorDM(motor, target->position, target->velocity);
                break;
            case MOTOR_COMMAND_SPEED:
                Speed_CtrlMotorDM(motor, target->velocity);
                break;
            case MOTOR_COMMAND_MIT:
                MIT_CtrlMotorDM(motor, target->position, target->velocity,
                                target->kp, target->kd, target->torque_ff);
                break;
            default:
                break;
        }
    }
}

void MotorControl_RequestMode(RobotMode_t mode)
{
    if (mode == ROBOT_MODE_IDLE || mode == ROBOT_MODE_TEACH || mode == ROBOT_MODE_RL) {
        requested_mode = mode;
    }
}

static void RunControlCycle(void)
{
    /* 本周期只采纳一次请求，执行中到达的请求留到下一周期。 */
    RobotMode_t cycle_mode = requested_mode;
    MotorFeedback_t feedback = {0};
    (void)MotorFeedback_GetLatest(&feedback);
    for (int i = 0; i < TOTAL_MOTOR_COUNT; i++) {
        if (HAL_GetTick() - feedback.motor[i].last_receive_time_ms >
            MOTOR_FEEDBACK_TIMEOUT_MS) {
            feedback.motor[i].valid = 0;
        }
    }

    if (cycle_mode != active_mode) {
        TeachControl_Reset();
        RLControl_Reset();
        ScrewControl_ResetMonitoring();
        if (cycle_mode == ROBOT_MODE_IDLE) {
            BuildInitialTargets();
        } else {
            PrepareModeEntry(&feedback);
        }
        active_mode = cycle_mode;
    }
    PreparePendingJointHolds(&feedback);

    switch (active_mode) {
        case ROBOT_MODE_TEACH:
            TeachControl_Update(&feedback, motor_commands);
            ScrewControl_Update(&feedback, motor_commands);
            break;
        case ROBOT_MODE_RL:
            RLControl_Update(&feedback, motor_commands);
            break;
        case ROBOT_MODE_IDLE:
        default:
            ScrewControl_Update(&feedback, motor_commands);
            break;
    }
    SendMotorCommands();
    PublishControlStatus();
}

void MotorControl_Task(void *argument)
{
    (void)argument;
    configASSERT(TeachTargetQueueHandle != NULL);
    configASSERT(osMessageQueueGetCapacity(TeachTargetQueueHandle) == 1U);
    configASSERT(osMessageQueueGetMsgSize(TeachTargetQueueHandle) == sizeof(TeachTarget_t));
    configASSERT(pdMS_TO_TICKS(MOTOR_CONTROL_PERIOD_MS) > 0);

    osDelay(1000);
    Motors_InitAll();
    BuildInitialTargets();
    osThreadFlagsSet(MotorFeedbackHandle, MOTOR_FEEDBACK_READY_FLAG);

    TickType_t last_wake_time = xTaskGetTickCount();
    uint32_t previous_start = HAL_GetTick();
    bool first_cycle = true;
    for (;;) {
        uint32_t cycle_start = HAL_GetTick();
        uint32_t interval = cycle_start - previous_start;
        if (!first_cycle && interval > motor_control_timing.max_start_interval_ms) {
            motor_control_timing.max_start_interval_ms = interval;
        }
        previous_start = cycle_start;
        first_cycle = false;
        RunControlCycle();
        uint32_t elapsed = HAL_GetTick() - cycle_start;
        motor_control_timing.last_cycle_ms = elapsed;
        if (elapsed > motor_control_timing.max_cycle_ms) {
            motor_control_timing.max_cycle_ms = elapsed;
        }
        if (elapsed > MOTOR_CONTROL_PERIOD_MS) {
            motor_control_timing.overrun_count++;
        }
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(MOTOR_CONTROL_PERIOD_MS));
    }
}
