# 双板底盘命令与反馈链路

## 构建与板级接线

```sh
qyg select dual_gimbal && cmake --preset Debug && cmake --build --preset Debug
qyg select dual_chassis && cmake --preset Debug && cmake --build --preset Debug
```

`SingleBoard`、`GimbalBoard`、`ChassisBoard` 预设已移除，仅保留 `Debug` / `Release`。所有配置统一生成 `build/<preset>/H7_Framework.elf` 和 `H7_Framework.map`。

`BoardTransport` 是可选功能模块，在模块清单 `Config/modules/<名称>.yaml` 中通过 `peripherals.board_transport` 段指定 CAN 总线及 `send` / `receive` 消息列表（默认清单 `default.yaml` 不启用任何运动模块或板间通信）：

```yaml
peripherals:
  board_transport:
    bus: FDCAN2
    send: [ChassisCmd]
    receive: [ChassisFeedback]
```

默认收发 Classic CAN。使用 CAN-FD 时，先在两端的 CubeMX 中将对应控制器的 Frame Format 设为
FD（支持无变速或带 BRS 的控制器），重新生成代码并执行 `./qyg board check`。控制器已支持 FD 时无需重复配置。
再将板间消息设为 FD。例如云台端使用以下配置，底盘端按实际接线把 `FDCAN2` 换为 `FDCAN3`，并互换收发列表。

```yaml
peripherals:
  board_transport:
    bus: FDCAN2
    fd: true
    send: [ChassisCmd]
    receive: [ChassisFeedback]
```

FD 使用标准 ID、8 字节载荷和原有编解码，不启用 BRS。两端帧格式必须一致，接收端会丢弃格式不符的帧。
仅开启控制器的 FD 能力不会改变板间帧格式。使用 FD 帧时须确认总线上所有节点和收发器均支持 FD，
QYG 会拦截与清单内 Classic CAN 电机或超级电容共线的配置。

示例清单 `dual_gimbal`、`dual_chassis` 的接线如下：

| 清单 | 本地应用 | 电机 CAN | 板间 CAN |
| --- | --- | --- | --- |
| `dual_gimbal` | RobotCmd、Gimbal、Shoot | DM: FDCAN1；Shoot: FDCAN3 | FDCAN2 |
| `dual_chassis` | Chassis（无 RobotCmd） | 车轮: FDCAN1；转向: FDCAN2 | FDCAN3 |

两块板的板间 CAN 收发器应连接到同一条 CAN 总线，并核对双方波特率、终端电阻和共地。QYG 根据清单生成 `board_config_generated.cpp`、`board_tasks_generated.c`、`control_task_generated.cpp` 和 `transport_generated.cpp`（未启用 `BoardTransport` 时不生成或移除残留文件），CMake 只保留通用构建流程。`.ioc` 不再声明默认 FreeRTOS 任务；公共任务属性保留在 `board_tasks_common.c`，`freertos.c` 仅调用 `Board_CreateTasks()`，并检查全部已创建任务句柄非空。

**纯发送模式约束**：当 `peripherals.board_transport.receive` 为空时，不注册 CAN 接收回调或静态 Daemon，`BoardTransport_IsOnline()` 始终返回 `false`，`BoardTransport_OfflineDurationMs()` 返回 `0`。发送提交成功不能用于推断对端在线。

**集中登记与扩展步骤**：
1. 在 `transport_protocol.h/.cpp` 新增 `MessageId` 及 `Encode`/`Decode`。
2. 在 [transport_registry.h](transport_registry.h) 新增 `TransportMessageTraits<Payload>` 特化（名称、标准 CAN ID、编解码、本地 Topic 与发布入口）。
3. 在 [qyg_modules.py](../../../Tools/ConfigGen/qyg_modules.py) 的 `TRANSPORT_MESSAGES` 登记同名条目（含 `tx_mode` 与依赖关系）。
4. 在 [test_qyg_modules.py](../../../Tools/Tests/test_qyg_modules.py) 补充编解码、收发与发布者唯一性测试。

## 线上格式

`Gimbal(1) -> Chassis(2)` 的 `ChassisCmd(1)`，标准 ID 为
`(source << 8) | (target << 5) | message = 0x141`。两种帧格式的 DLC 均为 8。

| 字节 | 内容 |
| --- | --- |
| 0 | 8 位序号，逐次发布递增，自然回绕 |
| 1 | 高 4 位协议版本 `1`；低 4 位 `ChassisMode` |
| 2–3 | `vx`，有符号小端 int16，单位 0.001 m/s |
| 4–5 | `vy`，有符号小端 int16，单位 0.001 m/s |
| 6–7 | `wz`，有符号小端 int16，单位 0.001 rad/s |

非法长度、版本、模式、非有限数值及编码范围外的速度会被拒绝。
发送使用 CAN BSP 的最新值周期槽；RobotCmd 每 10 个 1 ms 控制周期刷新一次。
RX 中断只核对 CAN ID、DLC 并复制完整帧和接收时间。控制任务解码和检查序号，
再按**实际接收时间**发布至本地 `Chassis_Command_Topic`。重复或回退序号不会延长命令有效期。
Chassis 每 1 ms 读取这个 Topic，距接收超过 100 ms 就进入 `ZERO_FORCE`。

`Chassis(2) -> Gimbal(1)` 的 `ChassisFeedback(2)` 固定标准 ID 为 `0x222`，
同为 8 字节载荷。字节 0 是序号；字节 1 的高 4 位是版本 `1`，
低 4 位中 bit 0 为 `enabled`、bit 1 为 `online`，bit 2–3 必须为零；
字节 2–7 分别为 `vx/vy/wz` 有符号小端 int16，单位依次为
`0.001 m/s`、`0.001 m/s`、`0.001 rad/s`。非法 ID、长度、版本、
保留位及编码超量程值会被拒绝。Chassis 每约 10 ms 发布一次本地反馈，
Transport 只在读到新的 Topic 状态时更新 CAN 最新值槽。云台接收中断只复制
帧与接收时间，控制任务校验后按接收时间发布到本地 `Chassis_Feedback_Topic`；
`RobotCmd_GetChassisFeedback()` 只返回 100 ms 内的新鲜 Topic 数据。

Transport 是构建期选定的固定协议适配层，不是 Router 或动态 Topic 路由。
两方向均在有效帧**实际接收时间**距上次合法及时帧超过 100 ms 后重建序号基准；
持续合法重复/回退序号只维持链路活性，不刷新 Topic 或重建基准。非法帧及延迟处理时已过期的帧也不能延长链路活性。
现有 8 字节协议没有会话标识，因此超时后新到达的合法旧帧无法与重启板首帧区分；
只有合法数据流中断后才允许重建基准；当前协议仍未解决会话防重放。
本协议无 ACK、重传、独立心跳或分包。命令和反馈均为 **latest-value** 连续状态；
将来不能丢的跨板事件应使用独立 FIFO，本次没有实现跨板事件传输。
CAN BSP 的离散命令 FIFO 已按 FDCAN1/2/3 分开，一条总线阻塞不影响其他总线，
但每条总线每次 1 ms 轮询最多尝试一帧。

## 链路在线与业务时效

两种板型各自持有静态 100 ms Daemon。`BoardTransport_Init()` 注册 CAN 回调及 Daemon，任一失败返回 false，Poll/Send 保持不可用。`BoardTransport_IsOnline()` 与 `BoardTransport_OfflineDurationMs()` 是薄只读诊断接口；Application 继续消费业务 Topic，不持有 Daemon。

Poll 在 bus、ID、大小、接收时效与 Decode 全部通过后 Feed，再检查序号。合法及时的重复序号能维持链路 Online，但不 Publish Topic；没有新序号时 Topic 仍会 stale。RX 时间戳保留，用于拒绝延迟处理的旧帧、按实际接收时间 PublishAt 和判断合法数据流是否中断。StatusTask 100 Hz CheckAll 统一报告跃迁，无堆分配、离线恢复 callback 或整车安全策略。详见 [Daemon](../Daemon/README.md)。

硬件实测需抓取 `0x141` 和 `0x222` 帧确认约 10 ms 刷新；断开板间 CAN
确认底盘超过 100 ms 时效门限后进入 `ZERO_FORCE`；单独重启云台板验证首帧恢复；
注入单总线堵塞验证其他总线不受影响，并量测 1 kHz 控制任务执行时间。

新增通信与队列不使用堆分配，也不创建新任务。`TransportTask.cpp` 实际承担
USB 遥测任务，与板间 CAN 的 `BoardTransport_Poll()` 是两个独立入口。
INS、Gimbal 和 Shoot 板内控制不经过此 Transport。扩展第三块板时新增对应
构建预设、BoardConfig、固定 TransportConfig 绑定以及该消息的编解码和接收发布入口。
