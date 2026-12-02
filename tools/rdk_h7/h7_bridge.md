# RDK X5 实机 H7 通信入口

本目录是部署到 RDK 的 `jcw_link_v2` 包中的 H7 适配文件；原有 mock/PTY 的 `bridge` 入口保留。新增入口为 `h7_bridge`，与 H7 当前载荷版本2协议匹配，不兼容旧模拟 JSON 协议。

## 启动与观察

RDK 终端执行，端口按真实识别结果选择，优先 `/dev/serial/by-id/...`：

```bash
cd ~/workspace/jcw_ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run jcw_link_v2 h7_bridge --ros-args -p port:=/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00
```

默认 `enable_targets=false`，只发04会话和03心跳，接收02反馈及83/84应答，不发送01电机目标。Ctrl+C退出，不会继续保活或重发目标。

另一终端 source 相同环境后：

```bash
ros2 topic echo /h7/status
ros2 topic echo /h7/feedback
ros2 topic echo /h7/joint_states
ros2 topic hz /h7/joint_states
```

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/h7/status` | std_msgs/String，JSON | 串口是否打开、会话确认、心跳往返时间、反馈接收年龄、目标拒绝原因、解析错误计数 |
| `/h7/feedback` | std_msgs/String，JSON | H7完整反馈：模式、遥控、会话、快照/控制代次、九电机、RL 左右夹紧确认、目标采用序号及拒绝原因 |
| `/h7/joint_states` | sensor_msgs/JointState | 九电机位置rad、力矩Nm；无速度数据，velocity为空；失效测量为NaN |
| `/h7/target` | jcw_h7_interfaces/H7Target | 策略产生的新目标，仅显式开启输出时允许转发 |

RL 模式的 `claw_clamped` 按 `left`、`right` 提供两路 0/1。1 表示确认夹紧，0 表示未确认夹紧。旧固件、非 RL 模式、遥控离线、会话失效或控制状态过期时，此字段为 `null`。实际承重确认由独立反馈产生。

新固件还提供同帧 `jaw_state.left/right`，包含 `UNKNOWN`、`OPENING`、`OPEN`、`CLOSING`、`CLOSED`、`FAULT`。旧 148 字节帧的 `jaw_state` 为 `null`。

桥先使用兼容握手。检测到 STM32 支持精简反馈后，在同一会话请求 156 字节的 RL 整帧，保留每 50 帧一次的完整诊断。精简帧中 `compact_feedback` 为 `true`，`target_status`、`command_age_ms` 和 `link_rejection` 为 `null`。九电机反馈、模式、遥控状态和目标回执保持原 JSON 字段。

串口打开不等于通信成功：需同时观察反馈在更新、`session_confirmed=true` 和心跳RTT。有控制板但没接电机时电机数据为空/NaN，readiness为MOTOR_FEEDBACK，属于预期现象。HOME或TEACH下readiness为MODE_OR_RC，不影响反馈接收。

`JointState.header.stamp` 是RDK接收时刻，不能当成电机硬件采样时刻。H7毫秒时间与RDK时钟没有同步；反馈中保留快照年龄及每台电机年龄。九电机名是物理电机名，尚未转换成URDF关节坐标。

## 初始姿态测试

先退出占用同一串口的节点，再在 RDK 上运行以下命令。H7 进入 RL 模式、遥控器在线、九台电机已使能且反馈有效时，节点每 50 ms 生成并发送一条初始姿态目标。此模式由节点生成目标，不需要启动策略或发布 `/h7/target`。

```bash
ros2 run jcw_link_v2 h7_bridge --ros-args -p port:=/dev/serial/by-id/usb-HDSC_CDC_Device_00000000050C-if00 -p initial_pose_test:=true
```

| 类型 | 电机与目标 |
| --- | --- |
| 位置 | L1 90°，L2 −90°，R1 0°，R2 60°，R3 90°。发送时换算为 rad。 |
| 力矩 | L3-C、L4-S、R4-C、R5-S 各 0 N·m。 |

先在 HOME 或 TEACH 启动测试节点。切换到 RL 前，让待观察的关节处于与初始角度不同的位置。切入 RL 后，观察关节是否回到初始角度，以及 `/h7/feedback` 的 `adopted_target_sequence` 是否更新。`/h7/status` 的 `readiness` 可用于查看发送条件，`targets_sent` 记录发出的目标数。

退出 RL、反馈过期或遥控器离线时停止发送测试目标。条件恢复后，仍在运行的测试节点会恢复发送。结束测试时切出 RL，并按 Ctrl+C 退出节点。

## RL目标接口

需要做动作实验时，停止只读节点，按同样命令增加 `-p enable_targets:=true`。该参数仅允许转发，节点不会自行生成动作；机器人模式仍由遥控器选择。

策略发布 `jcw_h7_interfaces/msg/H7Target.msg`：

- `header.stamp`：策略生成目标时的ROS时钟，必须新于上次目标且不超过100ms；`frame_id`固定为 `h7_motor_coordinates`。
- `generated_time_ms`：同一RDK上的 `int(time.monotonic()*1000) & 0xffffffff`，表示真实生成时刻，不允许在转发时刷新旧目标时间。
- `session_id`、`control_epoch`、`reference_sequence`：必须复制**策略实际采用的反馈**中的session_id、control_epoch、feedback_sequence，不得用当前最新反馈替换旧动作的参考编号。
- `targets[9]`：H7顺序 `L1,L2,L3-C,L4-S,R1,R2,R3,R4-C,R5-S`。下标 0、1、4、5、6 为位置 rad，下标 3、8 为套筒力矩 N·m，下标 2、7 为夹爪请求（无量纲，+1 夹紧，−1 松开，0 停止或解锁）。

ROS仿真顺序 `[joint1,joint2,joint3,joint4,joint5,Lclaw,Rclaw,Lscrew,Rscrew]` 对应 H7 下标 `[0,4,5,1,6,2,7,3,8]`。夹爪丝杠位置和拧螺丝速度必须先改成约定的力矩指令，不能直接搬用旧策略字段。零位、方向、减速比及策略观测仍须由双方核对，节点不默认完成标定。

目标只在回调时转发一次，不缓存重发。需要会话一致、RL 模式、遥控在线，当前九电机反馈已使能且新鲜，参考反馈可查且新鲜。L2 和 R3 的位置边界为 ±180°，L1、R1 和 R2 为 ±120°。拧螺丝为 ±1.5 N·m。只有收到新版固件的 RL 夹紧反馈扩展，节点才转发非零夹爪请求。H7 执行同样的目标限位，并处理超时。

H7目标200ms过期、参考200ms过期；RDK入口目前采取更严格的100ms反馈/目标年龄限制。策略停止输出后节点继续心跳，但**不会重复上一个目标延长其寿命**。H7对工具清零、普通关节保持的具体行为见 [协议](../../source/module/HostComm/host_protocol.md)。

旧 `/robot/target` 和mock话题不自动连接到该入口。未修改原 `bringup.launch.py`，单独运行本入口即可进行通信实验，避免同时启动旧模拟桥与策略。

## 文件与部署记录

RDK工作空间为 `/home/sunrise/workspace/jcw_ros2_ws`。

| 本目录文件 | RDK上的位置 |
| --- | --- |
| h7_protocol.py、h7_core.py、h7_bridge_node.py | src/jcw_link_v2/jcw_link_v2/ |
| test_h7.py、verify_ros_pty.py | src/jcw_link_v2/test/，远端虚拟串口脚本名为verify_h7_ros_pty.py |
| jcw_h7_interfaces/ | src/jcw_h7_interfaces/ |
| 本说明与协议文档 | src/jcw_link_v2/docs/ |

`jcw_link_v2/setup.py`增加 `h7_bridge = jcw_link_v2.h7_bridge_node:main` 入口；package.xml增加sensor_msgs、python3-serial、jcw_h7_interfaces运行依赖。新增接口包需要一起构建：

```bash
colcon build --packages-select jcw_h7_interfaces jcw_link_v2 --symlink-install
source install/setup.bash
```

2026-11-25，修改前已备份到 `/home/sunrise/workspace/backups/h7_before_20261125_105247.tar.gz`。两包构建通过；RDK上8项新测试与24项原模拟协议测试共32项通过。真实ROS节点与虚拟串口联调通过：默认输出关闭时01数量为0；显式开启时只转发一条合法目标，并拒绝越界和非RL模式目标。

H7上电后的实线ROS测试收到419帧，复测收到421帧，心跳往返约20ms，会话确认成功；两次均未发送电机目标。反馈显示HOME、遥控离线，九电机测量无效，因此这些结果仅验证通信，未验证带电机动作或策略部署。测试进程结束后关闭串口，不设置开机自启。

连续串口复测10秒共577帧，CRC错误0次，格式重同步2次；其中首秒后仍有1次格式异常，已自动恢复解析。首轮ROS实线记录另有1次CRC错误。当前已验证双向收发，但仍需结合转接器、接线及下位机发送路径排查少量异常，不能把短测结果视为长期稳定性验证。原始结果在RDK的 `records/h7_smoke_20261125.json`、`records/h7_stream_20261125.json`。
