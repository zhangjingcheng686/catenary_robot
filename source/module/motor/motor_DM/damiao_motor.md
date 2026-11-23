# 达妙电机模块说明

本模块负责达妙电机参数初始化、控制帧编码与反馈解码。接口见 [motor_DM.h](motor_DM.h)。当前工程由 [MotorControl.c](../../../task/MotorControl.c) 初始化并发送电机指令，由 [MotorFeedback.c](../../../task/MotorFeedback.c) 汇总反馈。

## 接入顺序

1. 系统启动时先初始化 CAN 接收列表和外设。
2. 分配并清零具有持续生命周期的 `DM_motor_t` 对象。
3. 调用对应型号的 `Motor_DM6248_sign()`、`Motor_DM4340_sign()` 或 `Motor_DM4310_sign()`，传入控制 CAN ID、反馈 CAN ID 和端口。型号初始化会注册反馈接收项。
4. 通过 `Motor_DM_Enable()` 发送使能指令，再按已配置模式发送控制目标。

以上过程当前已在 MotorControl 中完成，不应在其他任务重复创建或注册相同电机。控制 ID 与反馈 ID 由电机配置决定，两者不一定相同。

## 模式与接口

| 模式 | 宏 | 接口 | 参数 |
| --- | --- | --- | --- |
| MIT | `MIT_MODE` | `MIT_CtrlMotorDM()` | 位置 rad、速度 rad/s、Kp、Kd、前馈力矩 N·m |
| 位置速度 | `POS_MODE` | `PosSpeed_CtrlMotorDM()` | 位置 rad、速度参数 rad/s |
| 速度 | `SPD_MODE` | `Speed_CtrlMotorDM()` | 速度 rad/s |

软件通过模式相关 CAN ID 发送报文，电机端工作模式应与控制方式配套。五个普通关节采用位置速度模式，两个夹爪和两个拧螺丝电机采用 MIT 模式。遥控拧螺丝时位置、速度、Kp、Kd 均为零，仅设置前馈力矩。

两个拧螺丝电机在电机端配置为 MIT 模式。初始化及中间档初始目标均使用 MIT 零力矩。堵转检测参数见 [控制架构](../../../../doc/architecture/motor_control_architecture.md)。当前 ID 配置见下表。

## 当前九电机 ID 配置

2026-11-23：按厂家确认，电机基础 CAN ID 使用 `0x00..0x0F` 范围，本工程从 `0x01` 开始。CAN1 与 CAN2 是独立总线，允许跨总线使用相同编号。不要把 `0x101`、`0x201` 直接填写为电机基础 ID；普通关节的位置速度帧由 H7 在基础 ID 上加 `0x100` 得到。

本次将反馈 Master ID 与控制帧 ID 分开。下表均为十六进制，调试助手的 CAN ID 填“基础 CAN ID”，Master ID 填“反馈 Master ID”。

| 总线 | 电机 | 基础 CAN ID | 模式 | H7 控制帧 ID | 反馈 Master ID |
| --- | --- | --- | --- | --- | --- |
| CAN1 | 左臂1 / L1 | 0x01 | 位置速度 | 0x101 | 0x11 |
| CAN1 | 左臂2 / L2 | 0x02 | 位置速度 | 0x102 | 0x12 |
| CAN1 | 左夹爪 / L3-C | 0x03 | MIT | 0x003 | 0x13 |
| CAN1 | 左拧螺丝 / L4-S | 0x04 | MIT | 0x004 | 0x14 |
| CAN2 | 右臂1 / R1 | 0x01 | 位置速度 | 0x101 | 0x11 |
| CAN2 | 右臂2 / R2 | 0x02 | 位置速度 | 0x102 | 0x12 |
| CAN2 | 右臂3 / R3 | 0x03 | 位置速度 | 0x103 | 0x13 |
| CAN2 | 右夹爪 / R4-C | 0x04 | MIT | 0x004 | 0x14 |
| CAN2 | 右拧螺丝 / R5-S | 0x05 | MIT | 0x005 | 0x15 |

代码中两侧初始化都使用 `msg_id = 0x11U + (uint32_t)i` 注册反馈接收缓存。电机端必须逐台修改对应的 Master ID，保存并按调试助手要求重启、读回确认；H7 初始化不会自动修改电机内保存的参数。电机端若仍发送旧 Master ID，新的接收项就收不到对应反馈。

Master ID 是完整反馈 CAN 帧的标识符，不参与数据首字节 `ID | (ERR << 4)` 中的基础电机编号打包，因此将 Master ID 改为 0x11..0x15 不会重新引入状态位重叠。现有标准 CAN 接收范围为 0x000..0x7FF，无需修改滤波器、任务、队列或 CubeMX 配置；九电机在反馈快照及 LCD 上的排列顺序保持原样。后续新增同总线设备时还应检查其控制、反馈帧 ID 是否与此表冲突。

## 在本工程中生成动作

示教、拧螺丝和 RL 控制函数接收 `MotorCommand_t` 数组，更新目标后返回。以普通关节为例：

```c
/* 在周期控制函数内更新左臂电机 1，实际角度还须经过关节限位检查。 */
commands[0].mode = MOTOR_COMMAND_POSITION_SPEED;
commands[0].target.position = 30.0f * (3.1415926f / 180.0f);
commands[0].target.velocity = 3.0f;
commands[0].enabled = 1;
```

`SendMotorCommands()` 在同一控制任务中读取目标数组并调用驱动接口。`enabled` 是软件发送标志，不是电机硬件使能状态。

## 反馈与状态

`Motor_DM_Refresh()` 将 CAN 缓存字节解码为 `motor_msg.motor_angle`、`motor_msg.motor_speed`、`motor_msg.torque_current` 及状态码。当前由 MotorFeedback 任务周期刷新，其他控制逻辑使用反馈队列中的副本。

上传和控制所用的九电机反馈消息只包含位置、力矩、时间与有效状态等字段，不包含速度；驱动内部仍保留解码速度。

使能、失能、清错和保存零点接口分别为 `Motor_DM_Enable()`、`Motor_DM_Disable()`、`Motor_DM_Clear_Error()`、`Motor_DM_Save_Zero()`，实际调用也应经过唯一电机执行任务。电机量程、反馈完整性及通信失败处理见 [问题记录](../../../../doc/reviews/code_review_issues.md)。
