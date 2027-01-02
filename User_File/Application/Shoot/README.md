# Shoot 发射应用开发指南

Shoot 负责连续命令、离散事件和反馈。摩擦轮和拨弹盘各有独立的驱动实现，默认使用 DJI 电机。
ControlTask 负责初始化顺序与 1 ms 调度。接线和型号在板级清单中选择，安装方向、减速比和 PID 在机构参数中标定。

## 文件与框架接口

| 文件/接口 | 职责与调用约定 |
| --- | --- |
| [Shoot.hpp](Shoot.hpp) | 对外仅提供 Init 与 Update，保持任务调用入口 |
| [Shoot.cpp](Shoot.cpp) | 读命令、选择目标、控制许可、清理旧动作及发布反馈 |
| [ShootDrive.hpp](ShootDrive.hpp) | 摩擦轮和拨弹盘的初始化、快照、使能与目标提交接口 |
| [ShootFrictionDji.cpp](ShootFrictionDji.cpp) | 两台摩擦轮的速度环、方向和发送组 |
| [ShootLoaderDji.cpp](ShootLoaderDji.cpp) | 拨弹盘型号、传动比、方向、外环切换和发送组 |
| [ShootDji.hpp](ShootDji.hpp) | 两组共用的 PID 转换与带时间戳的提交逻辑 |
| [robot_params.yaml](../../../Config/robot_params.yaml) | 机构参数与 PID，构建期生成 `shoot_config_values.hpp` |
| [应用描述](../Builtin/Shoot/module.yaml) | 实现源码、电机角色、型号限制和发送组 |
| `AppMotors::shoot_*` | 通过清单的 `motor_bindings` 将应用角色映射到 `motors`，省略映射时使用同名电机 |

清单启用 Shoot 时，QYG 将上述三个实现文件列入 CMake 源码清单。仓库示例中 `single_board` 和
`dual_gimbal` 启用 Shoot，`default` 和 `dual_chassis` 关闭。未启用时 RobotCmd 拒绝射击事件。
自动生成的 ControlTask 启动时调用一次 `Shoot_Init()`，启用 Diagnostics 时记录初始化失败。
初始化失败后应用跳过硬件访问。在 RobotCmd_Update 之后每 1 ms 调用 `Shoot_Update()`，每 10 ms 发布反馈。

依赖约定见 [Application 指南](../README.md)、[Message Center](../../System/MessageCenter/README.md)
和 [DJI 驱动](../../Device/Peripheral/Motor/DJImotor/dji_motor.md)。

## 连续命令与离散动作

`MessageCenter::Shoot_Command_Topic` 保存最新的 ShootCmd；RobotCmd 是命令发布者，
Shoot 是消费者。RobotCmd 对 Shoot 按变化发布，不周期刷新同一状态。
Subscriber 仅在序号变化时 Read 成功，读取失败时本应用继续使用缓存命令。
**本应用没有命令年龄检查**；当前安全命令依赖 RobotCmd 的输入许可仲裁及失去许可时发布 OFF。移植时不能把 Read 成功当作新鲜度判断。

| 命令字段 | 当前处理 |
| --- | --- |
| `shoot_mode` | OFF 禁止三台电机输出、取消事件保持并清除本周期开始时积压的事件；ON 执行其余模式 |
| `friction_mode` | OFF 使用零速度目标；ON 使用正的命令速度，否则用默认 25 rad/s |
| `friction_speed_rad_s` | 两侧同号逻辑速度；默认右摩擦轮反向以匹配镜像安装 |
| `loader_mode=BURST` | 使用速度外环，取消事件角保持；非零 loader_speed 优先，否则用射速乘单弹角 |
| `loader_mode=REVERSE` | 使用速度外环；非零命令取负绝对值，否则用默认反转速度 |
| `loader_mode=STOP` | 无事件时为零速度；有事件时切角度外环，持续保持累加角目标 |
| `shoot_rate_hz` | BURST 中正值优先，否则默认 10 弹/s；乘单弹角得到拨弹盘 rad/s |

`STOP` 不是禁止事件发射；它是离散事件的消费模式。摩擦轮 OFF 也不禁止拨弹，
当前代码没有“摩擦轮达速后才拨弹”的条件。

`Shoot_Event_Queue` 容量为 8，保存 ShootOnce/ShootTriple，必须经 RobotCmd 的事件接口提交。
拨弹盘稳定 ready 后，STOP 每周期最多取一个事件，首次从反馈累计角起步，后续在目标上增加 1 或 3 个弹位。
事件被取出仅表示已累加逻辑目标，不表示电机到位或弹丸已发射；事件可以在前一发尚未到位时继续累加。
正常 ready 时 BURST/REVERSE 不消费队列，积压事件会留到再次进入 STOP。
OFF、初始化失败、拨弹盘未 ready，以及首次恢复 ready 的周期，均按队列长度有界清空事件，
取消事件角度保持并清除旧角目标。恢复首周期也清队列，以丢弃上次检查后、恢复前进入的请求。
其后的新单发/三连发事件从当前反馈角开始；不需要额外切换总开关，旧请求不会自动补执行。
首次上电和 OFF→ON 同样遵循此规则；生产者应在就绪后重新提交事件，不应自动重放被丢弃的请求。
`RobotCmd_PushShootEvent()` 成功仍只表示入队，不保证请求会被执行。

该恢复规则针对离散动作。BURST/REVERSE 仍是持续命令：驱动未 ready 时保护输出，
恢复后按仍有效的当前模式继续运行，不要求新的命令序号。摩擦轮的运行策略保持不变。

## 参数、单位与设备绑定

| 配置 | 默认参考与含义 |
| --- | --- |
| 摩擦轮编号 | 示例左 3、右 2，M3508/C620 |
| 拨弹编号 | 示例 8，默认 M3508，也支持 M2006 |
| `friction_left_reverse` / `friction_right_reverse` | 默认左 false、右 true，按实际安装方向分别设置 |
| `loader_reverse` | 默认 false，反向时驱动同时反转运动反馈与输出 |
| `loader_gear_ratio` | 转子转速与输出轴转速之比。0 沿用驱动默认值（M3508 约 19、M2006 为 36），直驱填 1，负值不通过 QYG 检查 |
| friction_gear_ratio | 1，摩擦轮直接使用电机转子，没有原厂减速箱 |
| default_friction_speed_rad_s | 25 rad/s，摩擦轮输出轴角速度；不等于弹丸初速 |
| one_bullet_angle_rad | 36° 转为约 0.62832 rad，拨弹盘每弹位角度 |
| default_rate_hz | 10 弹/s，与单弹角相乘得到约 6.28319 rad/s |
| reverse_speed_rad_s | -360°/s 转为约 -6.28319 rad/s |
| loader_angle_pid.output_limit | 2π rad/s，角度环给速度环的目标上限 |
| PID 周期 | 0.001 s，与控制任务 1 kHz 对应 |

摩擦轮只配置速度闭环；拨弹盘配置角度、速度、电流环，通过 Set_Outer_Loop 选择角度或速度入口。
PID 的输入输出单位由环位置决定：角度环输入 rad、输出 rad/s；拨弹速度环输出电流环目标，
电流环和摩擦轮速度环最终输出协议指令。配置中的增益和输出上限没有可靠实车整定记录，移植时按机构重新核对。

两个摩擦轮组成一个发送组，拨弹盘单独一个发送组。必须检查同一总线上每个 CAN 组的全部槽位，
不能与其他应用重复占用设备编号，也不能让多个逻辑组各自覆盖同一物理发送组。
更换电机时同步核对型号、减速比、反馈单位、逻辑方向、环配置和停止接口。

## 控制周期与反馈边界

```text
读取新序号命令（无新命令则保留缓存）
  → initialized 时读取三台电机快照
  → OFF / 未 ready / 恢复首周期时有界清理事件并取消旧角目标
  → 许可开启时请求使能 → 提交摩擦轮速度 → 按模式和事件提交拨弹速度或角度
  → Shoot_UpdateFeedback：使用本周期控制前的快照
  → 每十周期发布 Shoot_Feedback_Topic
```

反馈速度为输出轴 rad/s，拨弹角为输出轴累计 rad。online 需要三个电机都在线；
enabled 需要总开关 ON、两组快照均 ready，且本周期使能和目标提交成功。
快照早于本周期使能请求，许可变化可能下一周期才反映。发送槽接受目标不代表 CAN 已发送或机构已到位。
离线速度字段可能保留驱动最后一次值，消费者必须检查 online。

DJI 驱动对离线成员执行零输出保护。应用把就绪状态与软件提交结果分开判断，单台离线不会自动停用其余电机。
初始化时两组都须成功提交失能请求。运行中任一组使能或目标提交失败时，两组均请求失能，
取消角度保持并清空旧事件。失能提交失败时，后续周期只重试失能，成功后下一周期才能重新请求使能。
恢复时仍遵守前述事件丢弃与持续命令规则。当前没有摩擦轮达速、热量、裁判系统或堵转互锁。

## 按函数阅读当前代码

- 更换接线时核对角色和发送组。更换安装方式时调整 `shoot` 的方向、减速比与 PID，并重新标定。
- 只换摩擦轮或拨弹机构时，实现 [ShootDrive.hpp](ShootDrive.hpp) 中对应的一个命名空间。
  在应用描述的 `sources` 中替换对应源码，同步更新该组的电机约束和发送组。每个接口仅保留一个实现。
- 驱动在 `Init` 注册设备，在 `ReadMotion` 返回输出轴快照。先请求使能才能进入 ready。
  `SubmitSpeed` 使用 rad/s，`SubmitAngle` 使用累计 rad。未就绪时由驱动保护输出，提交函数只报告软件提交结果。
- 替换策略时从 [Shoot.cpp](Shoot.cpp) 的 `Shoot_ApplyCommand` 入手。
  `Shoot_DiscardActions` 负责有界清理，`Shoot_UpdateFeedback` 使用控制前快照。
  [模拟执行器测试](../../../Tools/Tests/shoot_host.cpp) 展示了如何脱离板级驱动验证控制策略。

## 命令例程：连发与单发

下面是 RobotCmd 侧的目标与事件组织方式。当前 RobotCmd_Update 会用输入仲裁结果覆盖缓存，
因此应接入实际选中的输入映射路径；不能另建任务并发调用这些接口争用命令所有权。

<details>
<summary>展开：连发命令</summary>

```cpp
ShootCmd command;
command.shoot_mode = ShootMode::ON; // 允许发射机构主动输出。
command.friction_mode = FrictionMode::ON;
command.friction_speed_rad_s = 25.0f; // 摩擦轮输出轴目标，不是弹速。
command.loader_mode = LoaderMode::BURST;
command.shoot_rate_hz = 5.0f; // 5 弹/s，零 loader_speed 时由单弹角换算拨弹速度。
command.loader_speed_rad_s = 0.0f;
RobotCmd_SetShoot(command);
```

</details>

<details>
<summary>展开：单发请求与队列返回值</summary>

```cpp
ShootCmd command;
command.shoot_mode = ShootMode::ON;
command.friction_mode = FrictionMode::ON;
command.loader_mode = LoaderMode::STOP; // 离散事件只在 STOP 模式中消费。
RobotCmd_SetShoot(command);
ShootEvent event;
event.type = ShootEventType::ShootOnce;
bool accepted = RobotCmd_PushShootEvent(event); // 在按钮边沿调用一次，不能每 1 ms 重复提交。
if (!accepted) // Shoot 未编入、输入未获许可或 FIFO 已满；由输入层决定提示或后续重试。
{
    // 在调用方记录请求失败；不要在控制周期阻塞等待队列腾出空间。
}
```

</details>

## 移植验证顺序

1. 核对总线、编号、发送组所有权、反馈时效、转向与减速比。
2. 验证 Init 失败和总开关 OFF 路径；检查上层失联能持续发布 OFF。
3. 单独验证摩擦轮速度与拨弹盘角度/速度方向，再整定控制器。
4. 验证 STOP 单发/三连发累加、BURST/REVERSE 切换、OFF 清队列以及队列满返回值；验证掉线取消未完成角目标、
   掉线期间和恢复首周期丢弃事件、恢复后新事件从当前反馈角开始。
5. 检查反馈 online/ready、控制前快照延迟及离线字段语义；按实车需求补充互锁和恢复策略。

命令所有权、发布时序和反馈读取例程见 [RobotCmd 指南](../RobotCmd/README.md)。

在仓库根目录执行 `python3 -B -m unittest Tools.Tests.test_shoot` 验证模拟执行器。
固件只构建当前选择的配置。未启用 Shoot 的清单不会编译上述实现。
实机验证仍需覆盖电机闭环、CAN 负载、机构弹位、卡弹与发射许可条件。
