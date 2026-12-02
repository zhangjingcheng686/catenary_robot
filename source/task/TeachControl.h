#ifndef TEACH_CONTROL_H
#define TEACH_CONTROL_H

#include "MotorControl.h"

/* --- 运动速度定义 --- */
#define DEMO_FOLLOW_VELOCITY          3.0f     // 普通关节跟随速度

/* --- 电机与数组索引定义 --- */
#define LEFT_CLAW_ARRAY_INDEX          2        // 左夹爪在左臂指针数组中的位置
#define RIGHT_CLAW_ARRAY_INDEX         3        // 右夹爪在右臂指针数组中的位置

// 新增：特定普通关节的全局索引
#define LEFT_JOINT_2_INDEX             1        // 左2电机在全局的目标数组索引
#define RIGHT_JOINT_3_INDEX            5        // 右3电机在全局的目标数组索引

/* --- 普通关节绝对角度安全门禁 --- */
#define NORMAL_JOINT_TARGET_MIN_DEG   -120.0f
#define NORMAL_JOINT_TARGET_MAX_DEG    120.0f

// 新增：左2与右3专属的物理限位
#define SPECIAL_JOINT_TARGET_MIN_DEG  -120.0f
#define SPECIAL_JOINT_TARGET_MAX_DEG   120.0f

/* 切换模式时清除本地目标，下次 Update 重新读取队列并检查时间。 */
void TeachControl_Reset(void);
/* 由同一个 MotorControl_Task 在 Update 后读取，不跨任务读取私有状态。 */
TargetCheckStatus_t TeachControl_GetStatus(uint8_t *rejected_motor);
void TeachControl_Update(const MotorFeedback_t *feedback,
                         MotorCommand_t commands[TOTAL_MOTOR_COUNT]);

#endif /* TEACH_CONTROL_H */
