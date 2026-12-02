#ifndef ROBOT_MESSAGES_H
#define ROBOT_MESSAGES_H

#include <stdint.h>

#define ROBOT_MOTOR_COUNT  9
#define TEACH_TARGET_COUNT 7
#define ROBOT_MOTOR_FEEDBACK_TIMEOUT_MS 500U

typedef enum {
    ROBOT_MODE_IDLE = 0,
    ROBOT_MODE_RL,
    ROBOT_MODE_TEACH
} RobotMode_t;

/* 示教目标，输入含义沿用当前示教器协议。 */
typedef struct {
    /* 左1、左2、左夹爪、右1、右2、右3、右夹爪，单位为度。 */
    float input_deg[TEACH_TARGET_COUNT];
    uint32_t receive_time_ms;
} TeachTarget_t;

/* 内部统一目标：普通关节使用位置/速度，四个工具使用纯力矩。 */
typedef struct {
    float position;       /* rad */
    float velocity;       /* rad/s */
    float kp;
    float kd;
    float torque_ff;      /* N·m */
} MotorTarget_t;

typedef struct {
    MotorTarget_t motor[ROBOT_MOTOR_COUNT];
    uint32_t sequence;
    uint32_t receive_time_ms;
    uint32_t session_id;
    uint32_t session_generation; /* H7-local connection generation, never sent by RDK. */
    uint32_t control_epoch;      /* Echo H7's current mode generation. */
    uint32_t generated_time_ms;  /* RDK monotonic clock; not subtracted from H7 time. */
    uint32_t reference_sequence;
    uint32_t reference_time_ms;  /* H7 snapshot time recovered from feedback history. */
} RLCommand_t;

#define ROBOT_TARGET_TIMEOUT_MS 200U
#define ROBOT_REFERENCE_TIMEOUT_MS 200U
#define ROBOT_RL_FEEDBACK_TIMEOUT_MS 100U

typedef enum {
    RL_REASON_NONE = 0,
    RL_REASON_WAIT,
    RL_REASON_SESSION,
    RL_REASON_MODE,
    RL_REASON_SEQUENCE,
    RL_REASON_REFERENCE,
    RL_REASON_EXPIRED,
    RL_REASON_INVALID,
    RL_REASON_LIMIT,
    RL_REASON_FEEDBACK,
    RL_REASON_TOOL_LOCK
} RLRejectReason_t;

typedef struct {
    uint32_t session_id;
    uint32_t generated_time_ms;
    uint32_t receive_time_ms;
    uint16_t received_sequence;
    uint16_t applied_sequence;
    uint8_t have_received;
    uint8_t have_applied;
    uint8_t reason;
    uint8_t rejected_motor;
} RLControlReport_t;

/* 单个电机的反馈。 */
typedef struct {
    float position;       /* rad */
    float torque;         /* N·m */
    uint32_t last_receive_time_ms;
    uint8_t error_code;
    uint8_t valid;
} MotorFeedbackItem_t;

/* 一份消息包含全部9个电机的反馈。 */
typedef struct {
    MotorFeedbackItem_t motor[ROBOT_MOTOR_COUNT];
    uint32_t sequence;
    uint32_t publish_time_ms;
} MotorFeedback_t;

/* 仅用于观察控制结果，不参与电机指令计算。 */
typedef enum {
    TARGET_STATUS_WAIT = 0,
    TARGET_STATUS_ACTIVE,
    TARGET_STATUS_EXPIRED,
    TARGET_STATUS_INVALID,
    TARGET_STATUS_LIMIT,
    TARGET_STATUS_INACTIVE
} TargetCheckStatus_t;

typedef enum {
    SCREW_STATUS_IDLE = 0,
    SCREW_STATUS_RUN_POSITIVE,
    SCREW_STATUS_RUN_NEGATIVE,
    SCREW_STATUS_FEEDBACK_OLD,
    SCREW_STATUS_STALL_LOCK,
    SCREW_STATUS_TORQUE_LOCK,
    SCREW_STATUS_REMOTE_OFF,
    SCREW_STATUS_RL_BLOCKED
} ScrewControlStatus_t;

typedef enum {
    CLAW_FEEDBACK_UNKNOWN = 0,
    CLAW_FEEDBACK_OPENING,
    CLAW_FEEDBACK_OPEN,
    CLAW_FEEDBACK_CLOSING,
    CLAW_FEEDBACK_CLOSED,
    CLAW_FEEDBACK_FAULT
} ClawFeedbackState_t;

typedef struct {
    uint32_t publish_time_ms;
    RobotMode_t mode;              /* 实际完成本周期控制的模式。 */
    uint8_t remote_online;
    uint8_t teach_online;
    uint8_t teach_seen;
    TargetCheckStatus_t target_status; /* 当前模式的目标检查结果，示教与 RL 共用。 */
    uint8_t target_rejected_motor;  /* 九电机索引；255 表示没有。 */
    ScrewControlStatus_t screw[2]; /* 左、右拧螺丝状态。 */
    uint8_t claw_clamped_mask;      /* RL 模式下已完成夹紧，bit0 左、bit1 右。 */
    uint8_t claw_states;            /* RL 开合状态，每侧 3 位，低位为左爪。 */
    uint32_t control_epoch;
    RLControlReport_t rl;
} RobotControlStatus_t;

#endif
