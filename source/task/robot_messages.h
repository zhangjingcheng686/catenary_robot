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

/* 为后续 MIT 控制预留完整目标字段。 */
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
} RLCommand_t;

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

typedef struct {
    uint32_t publish_time_ms;
    RobotMode_t mode;              /* 实际完成本周期控制的模式。 */
    uint8_t remote_online;
    uint8_t teach_online;
    uint8_t teach_seen;
    TargetCheckStatus_t target_status; /* 当前模式的目标检查结果，示教与 RL 共用。 */
    uint8_t target_rejected_motor;  /* 九电机索引；255 表示没有。 */
    ScrewControlStatus_t screw[2]; /* 左、右拧螺丝状态。 */
} RobotControlStatus_t;

#endif
