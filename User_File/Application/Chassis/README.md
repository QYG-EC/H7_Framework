# 四舵轮底盘 Application

当前实现为四舵轮底盘示范：4 台 M3508 行走电机、4 台 GM6020 舵向电机（**均使用电流控制模式**，舵向 1:1 直驱）。
Application 负责命令校验、平移加减速斜坡、停车保舵减速、四舵轮正逆解、最短转向、`cos³` 轮速补偿、四轮同比限速、单轮换向零速制动及反馈估计；DJI Device 执行电机闭环与分组提交。
`Config/robot_params.yaml` 中 `chassis.calibration_confirmed` 默认为 `false`，机械尺寸、电机方向、单圈舵向零位与 PID 均须实车标定后再启用输出。

## 移植入口与框架接口

| 文件 | 移植或重新开发时负责什么 |
| --- | --- |
| [Chassis.hpp](Chassis.hpp) | 保留初始化与周期更新两个公开入口 |
| [robot_params.yaml](../../../Config/robot_params.yaml) | 标定确认开关、几何尺寸、传动比、编号/方向、单圈舵角零位、限幅斜坡与 PID 参数（构建期生成 `chassis_config_values.hpp`） |
| [Chassis.cpp](Chassis.cpp) | 私有设备、配置校验、平移规划、停车保舵、四舵运动学、换向制动与反馈反解 |
| [SingleBoard 任务](../../Task/Control_Task.cpp) | RobotCmd 更新之后调用底盘，1 kHz 调度 |
| [ChassisBoard 任务](../../Task/Control_Task_Chassis.cpp) | Transport 轮询之后调用底盘，1 kHz 调度 |
| [RobotCmd](../RobotCmd/RobotCmd.cpp) | 统一组织并发布命令，底盘命令每 10 ms 刷新 |
| [BoardMotors](../../../User_Config/Board/board_motors.h) | 提供行走轮和舵向电机的总线与 ID，接线变动核对清单中的 motors |
| [消息类型](../../System/MessageCenter/message_types.h) | 命令、反馈及模式的唯一数据契约 |
| [Transport 指南](../../System/Transport/README.md) | 双板命令和反馈的编码、解码、时效约定 |
| [根 CMake](../../../CMakeLists.txt) | 板型选择、新增源文件及 include 注册 |

### 对外函数与调用顺序

| 接口 | 调用时机 | 实现职责 |
| --- | --- | --- |
| `bool Chassis_Init(void)` | 所选 ControlTask 启动时仅调用一次 | 校验静态配置、清空应用状态、注册 4×M3508 与 4×GM6020、绑定发送组并请求失能 |
| `void Chassis_Update(void)` | 同一个 ControlTask 每 1 ms 调用 | 读取命令与快照、裁决使能/复位、规划与解算目标、提交输出，100 Hz 发布反馈 |

SingleBoard 的顺序是输入更新 → RobotCmd → Gimbal → Chassis → Shoot，其中只调度已编入的应用。
ChassisBoard 的顺序是 `BoardTransport_Poll()` → `Chassis_Update()`，该板不运行 RobotCmd。
两份任务当前都忽略初始化返回值；应用内部 `initialized` 阻止失败后的正常控制。
需要启动诊断时在已有初始化位置处理返回值，不在周期里重复 Init。

SingleBoard 默认 `H7_APP_CHASSIS=OFF`；ChassisBoard 固定开启，GimbalBoard 不编译本应用。
CMake 仅在 `H7_APP_CHASSIS=ON` 时加入 Chassis.cpp；关闭时不编译、不调度本应用，也不发布本地底盘反馈。
应用内部保留完整实现，单板任务边界控制 include、初始化与更新。GimbalBoard 仍通过 Transport 接收远端底盘反馈。
不用另建控制任务，也不要在 CAN 接收中断中调用底盘更新。

### 命令与反馈

| 通道 | 来源与去向 | 字段及约束 |
| --- | --- | --- |
| `Chassis_Command_Topic` | SingleBoard 的 RobotCmd，或 ChassisBoard 的 Transport → 底盘 | vx/vy 为 m/s，wz 为 rad/s，100 ms 内有效，须为有限值 |
| `Chassis_Feedback_Topic` | 底盘 → 本地消费者/Transport | 估计 vx/vy/wz，八电机 online 与有效提交使能 enabled，100 Hz 发布 |

`ReadFresh()` 失败、模式超出 `ZERO_FORCE..ROTATE` 或存在非有限速度值时，应用统一撤销输出许可并复位控制器。
恰好 100 ms 的命令仍有效；发送者应定期刷新静止目标，不能只在数值变化时发布。
由已有 RobotCmd/Transport 保持通道写入职责，底盘不要自己发布自己的命令。

| 模式 | 当前底盘示范实际处理 |
| --- | --- |
| `ZERO_FORCE` | 两组请求失能并清零协议输出，不保持舵角闭环 |
| `NO_FOLLOW` | 按车体坐标速度执行平移斜坡、停车保舵与四舵逆解 |
| `FOLLOW_GIMBAL_YAW` | 同上（示范未接入云台相对角 Topic，不执行相对角跟随闭环） |
| `ROTATE` | 同上，并禁用 `cos³` 小角补偿死区与停车保舵 |

## 机构参数与控制链

- **行走轮（4×M3508，电流模式 `0x200`，反馈 `0x201~0x204`）**：速度目标 `rad/s` → DJI 速度 PID → 协议电流原始值（参考限幅 ±8192，即 ±10 A；协议上限 ±16384）。
- **舵向（4×GM6020，电流模式 `0x1FE`，反馈 `0x205~0x208`）**：累计角度目标 `rad` → 角度 PID（输出限幅 `320 rpm ≈ 33.51 rad/s`）→ 速度 PID → 协议电流原始值（参考限幅 ±9000；协议上限 ±16384）。**电调必须配置为电流控制模式（非 0x1FF 电压模式）。**
- GM6020 累计角从首帧绝对编码器值起步；`Chassis_ConfigValid()` 强制要求 `steer_gear_ratio == 1.0f`，禁止将多圈减速机构误当作单圈绝对零位使用。

| 配置 | 含义与移植要求 |
| --- | --- |
| `calibration_confirmed` | 默认 `false`；确认接线、方向、零位与 PID 后再改为 `true` |
| `half_length_m` / `half_width_m` | 轮模块到车体中心的半长/半宽（m），必须为正 |
| `wheel_radius_m` | 有效轮半径（m），用于轮速与线速度转换，必须为正 |
| `wheel_gear_ratio` / `steer_gear_ratio` | 行走减速比（默认 19.0）与舵向直驱比（强制 1.0） |
| 清单 `motors.chassis_wheel_*` / `motors.chassis_steer_*` | 每组四台电机共用同一总线与发送帧，编号不可重复 |
| `wheel_reverse[4]` / `steer_reverse[4]` | 行走正转前进、舵向逆时针为正的逻辑方向翻转标志 |
| `steer_offset_rad[4]` | 先确认 `reverse`，再测各轮朝向车体 `+X` 时的舵向输出轴单圈角度并以度填入 YAML 的 `steer_offset_deg` |
| `max_translation_m_s` / `max_rotation_rad_s` | 平移合速度上限（m/s）与旋转角速度上限（rad/s） |
| `translation_accel_m_s2` / `translation_decel_m_s2` | 平移 X/Y 独立加速与减速斜率（m/s²）；换向前先按减速斜率归零 |
| `stop_speed_m_s` | 单轮近零线速度阈值（m/s），低于时清零轮速并保持当前舵角 |
| `compensation_deadband_rad` | 非 `ROTATE` 模式下免除 `cos³` 衰减的舵角误差死区（rad） |
| `wheel_speed_pid` / `steer_angle_pid` / `steer_speed_pid` | 参考初值，含可选 `d_filter_cutoff_hz`（透传至 `Class_PID` D 支路一阶 IIR）；实车须按 rad/rad/s 整定 |
| `feedback_alpha` | 1 kHz 更新的一阶平滑权重，范围 `(0, 1]` |

### 坐标约定与运动学

前为 `+X`、左为 `+Y`、逆时针为正。轮序 0～3 依次对应左前、右前、左后、右后：

| 轮序 | 位置 `(x, y)` | 逆解速度分解 |
| --- | --- | --- |
| 0 左前 | `(+L, +W)` | `vx_i = vx - wz * y`，`vy_i = vy + wz * x` |
| 1 右前 | `(+L, -W)` | 同上 |
| 2 左后 | `(-L, +W)` | 同上 |
| 3 右后 | `(-L, -W)` | 同上 |

1. **平移斜坡规划**：先对命令 `(vx, vy)` 做防溢出模长限幅，再对 X/Y 分别做加减速斜坡（反向请求先以减速斜率归零），规划后二次限幅。
2. **停车保舵减速**：非 `ROTATE` 且 `wz == 0` 时，从平移收杆后锁定上一周期四轮舵角，将仍在减速的规划平移向量投影到锁定轮向计算轮速，投影线速度的绝对值低于停车阈值时轮速目标清零，停车后继续保舵直到下一次平移或旋转。
3. **最短转向与 `cos³` 补偿**：舵角误差经 `remainder(..., 2π)` 折返至 `[-π, π]`；绝对误差大于 `π/2` 时翻转轮速并将误差减 `π`。行走目标乘以 `max(0, cos(compensation_error))³`，避免大舵角误差时拖动打滑。
4. **四轮同比限速**：单轮上限为 `(max_translation + max_rotation * hypot(L, W)) / wheel_radius`，任一轮超限时四轮按相同比例缩放，保持合速度方向不畸变。
5. **单轮换向零速制动**：单轮目标速度换向时先输出零速闭环制动，待原方向实测轮速降至 `1.0 rad/s` 以内后，再以 `translation_accel_m_s2 / wheel_radius_m` 斜坡反向起步。
6. **非正方形通用反解**：`vx = Σwheel_vx / 4`、`vy = Σwheel_vy / 4`、`wz = Σ(-y * wheel_vx + x * wheel_vy) / (4 * (L² + W²))`。

## 安全、掉线与反馈的实际边界

设备在线由 DJI 快照读取 Daemon 即时状态，Control/Send 不等待低频检查即可清零离线电机。
StatusTask 的 DJI ServiceAll 还会独立覆盖安全帧并清积分，即使 App 不再调用 Control/Send。
Application 每周期聚合八台电机的在线状态：未确认标定、命令过期/非法、`ZERO_FORCE` 或任一电机离线时，立即对两个发送组请求失能并复位控制器与规划状态。
恢复采用自动恢复策略：先根据功能与在线条件调用 `RequestEnabled(true)`，随后检查八台电机全部 `ready`；首次就绪、恢复或模式切换的首周期仅捕获当前舵角并保持行走目标为零，下一周期才进入运动控制。
若任一发送组 `Control()` 提交失败或采样后失联，立即对两组请求失能并复位状态，下周期重新捕获姿态。
`ResetPID()` 重建 `Class_PID` 以清空积分、微分与滤波历史，同时保留调试器在线修改的增益与限幅。
零电流请求不等于机械制动或车体立即停止，实际送达还取决于 CAN 链路。

`ChassisFeedback` 每 10 周期（100 Hz）发布一次：`online` 表示八台电机均在线；`enabled` 表示功能许可、八台电机 `ready` 且本周期两组输出均提交成功。离线时速度反馈立即清零，在线时按 1 kHz 一阶低通更新。消费者仍须检查 `online` 与 `enabled`。

## 重新开发时改哪些函数

| 内部对象/函数 | 职责与修改位置 |
| --- | --- |
| `ChassisContext` | 唯一私有设备所有者、规划状态、换向制动状态与反馈缓存；保留静态生命周期 |
| `Chassis_ConfigValid()` | 启动期机构参数、电机编号唯一性与直驱比检查 |
| `PlanTranslation()` / `HoldSteeringDuringStop()` | 平移加减速斜坡与收杆保舵策略 |
| `Chassis_ResolveCommand()` | 标定门控、时效/有限值校验、模式切换复位与速度限幅；接入云台相对角跟随可从此处扩展 |
| `Chassis_CalculateTargets()` / `WheelReversal` | 四舵轮逆解、最短转向、`cos³` 补偿、同比限速与单轮换向制动 |
| `Chassis_EstimateVelocity()` | 与前向模型配套的非正方形四轮速度反解 |
| `Chassis_Init()` | 4×M3508 + 4×GM6020（电流模式）注册及两个发送组绑定 |
| `Chassis_Update()` | 命令新鲜度、输出许可、首周期捕获、组提交失败保护与 100 Hz 反馈发布 |

只换参数时改 `Config/robot_params.yaml` 的 `chassis` 节，电机绑定见清单的 `motors`；更换底盘构型（如麦轮/全向轮）时同步修改设备配置、前向/逆向运动学与反馈反解。
同一物理发送组不能被多个逻辑组分别绑定，周期内不能阻塞等待反馈、动态分配或输出阻塞日志。

## 内部代码例程

以下折叠代码概括关键阶段实现，完整源码以 [Chassis.cpp](Chassis.cpp) 为准，不可在另一翻译单元重复注册设备。

<details>
<summary>Chassis_CalculateTargets()：四舵轮逆解、最短转向、cos³ 补偿与同比限速</summary>

```cpp
void Chassis_CalculateTargets(const ChassisConfig& config, const ChassisVelocity& velocity,
                              bool rotating, const float current_angle_rad[4],
                              float wheel_target_rad_s[4], float steer_target_rad[4])
{
    float maximum = 0.0f;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        float x = 0.0f;
        float y = 0.0f;
        WheelPosition(config, i, x, y);
        const float vx = velocity.vx_m_s - velocity.wz_rad_s * y;
        const float vy = velocity.vy_m_s + velocity.wz_rad_s * x;
        const float speed = std::hypot(vx, vy);
        steer_target_rad[i] = current_angle_rad[i];
        wheel_target_rad_s[i] = 0.0f;
        if (speed < config.stop_speed_m_s)
        {
            continue;
        }

        float error = Wrap(std::atan2(vy, vx) + config.steer_offset_rad[i] - current_angle_rad[i]);
        float direction = 1.0f;
        if (std::fabs(error) > kPiRad / 2.0f)
        {
            error -= std::copysign(kPiRad, error);
            direction = -1.0f;
        }
        steer_target_rad[i] += error;

        const float compensation_error =
            !rotating && std::fabs(error) < config.compensation_deadband_rad ? 0.0f : error;
        const float cosine = std::fmax(0.0f, std::cos(compensation_error));
        wheel_target_rad_s[i] =
            (speed / config.wheel_radius_m) * direction * cosine * cosine * cosine;
        maximum = std::fmax(maximum, std::fabs(wheel_target_rad_s[i]));
    }

    const float limit = Chassis_MaxWheelSpeed(config);
    if (maximum > limit)
    {
        const float scale = limit / maximum;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            wheel_target_rad_s[i] *= scale;
        }
    }
}
```

</details>

<details>
<summary>Chassis_EstimateVelocity()：非正方形通用四轮运动学反解</summary>

```cpp
ChassisVelocity Chassis_EstimateVelocity(const ChassisConfig& config,
                                         const float wheel_speed_rad_s[4],
                                         const float steer_angle_rad[4])
{
    ChassisVelocity velocity{};
    const float radius_squared = config.half_length_m * config.half_length_m +
                                 config.half_width_m * config.half_width_m;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        float x = 0.0f;
        float y = 0.0f;
        WheelPosition(config, i, x, y);
        const float heading = steer_angle_rad[i] - config.steer_offset_rad[i];
        const float speed = wheel_speed_rad_s[i] * config.wheel_radius_m;
        const float vx = speed * std::cos(heading);
        const float vy = speed * std::sin(heading);
        velocity.vx_m_s += vx * 0.25f;
        velocity.vy_m_s += vy * 0.25f;
        velocity.wz_rad_s += (-y * vx + x * vy) / (4.0f * radius_squared);
    }
    return velocity;
}
```

</details>

<details>
<summary>Chassis_Update()：使能裁决、首周期捕获、保舵/逆解与失败保护</summary>

```cpp
void Chassis_Update(void)
{
    ChassisCmd command{};
    const bool command_fresh = MessageCenter::Chassis_Command_Topic.ReadFresh(
        command, kChassisCommandMaxAgeUs);

    if (ctx.initialized)
    {
        float wheel_speed[4]{};
        float steer_angle[4]{};
        bool online = true;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            const auto wheel = ctx.wheel_motor[i].GetMotionSnapshot();
            const auto steer = ctx.steer_motor[i].GetMotionSnapshot();
            wheel_speed[i] = wheel.output_speed;
            steer_angle[i] = steer.output_total_angle;
            online = online && wheel.online && steer.online;
        }

        const ChassisVelocity measured = online
                                             ? Chassis_EstimateVelocity(kChassisConfig, wheel_speed, steer_angle)
                                             : ChassisVelocity{};
        ChassisVelocity target{};
        bool reset = false;
        const bool enabled = Chassis_ResolveCommand(
            kChassisConfig, ctx.control, command, command_fresh, online, target, reset);
        if (reset)
        {
            ResetControllers();
        }

        ctx.outputs_submitted = RequestEnabled(enabled);
        bool ready = enabled && ctx.outputs_submitted;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            ready = ctx.wheel_motor[i].GetMotionSnapshot().ready &&
                    ctx.steer_motor[i].GetMotionSnapshot().ready && ready;
        }

        if (ready)
        {
            float wheel_target[4]{};
            float steer_target[4]{};
            if (reset)
            {
                for (unsigned i = 0U; i < 4U; ++i)
                {
                    steer_target[i] = steer_angle[i];
                }
            }
            else
            {
                PlanTranslation(kChassisConfig, command,
                                ctx.planned_vx_m_s, ctx.planned_vy_m_s, target);
                if (HoldSteeringDuringStop(kChassisConfig, command, ctx.translation_stop_pending))
                {
                    target.wz_rad_s = 0.0f;
                    for (unsigned i = 0U; i < 4U; ++i)
                    {
                        steer_target[i] = ctx.previous_steer_target[i];
                        const float heading = steer_target[i] - kChassisConfig.steer_offset_rad[i];
                        const float projected_speed = target.vx_m_s * std::cos(heading) +
                                                      target.vy_m_s * std::sin(heading);
                        wheel_target[i] = std::fabs(projected_speed) < kChassisConfig.stop_speed_m_s
                                              ? 0.0f
                                              : projected_speed / kChassisConfig.wheel_radius_m;
                    }
                }
                else
                {
                    Chassis_CalculateTargets(kChassisConfig, target,
                                             command.mode == ChassisMode::ROTATE,
                                             steer_angle, wheel_target, steer_target);
                }
            }

            for (unsigned i = 0U; i < 4U; ++i)
            {
                ctx.previous_steer_target[i] = steer_target[i];
                wheel_target[i] = ctx.wheel_reversal[i].Update(wheel_target[i], wheel_speed[i]);
            }

            const bool wheel_ok = ctx.wheel_group.Control(
                wheel_target[0], wheel_target[1], wheel_target[2], wheel_target[3]);
            const bool steer_ok = ctx.steer_group.Control(
                steer_target[0], steer_target[1], steer_target[2], steer_target[3]);
            ctx.outputs_submitted = wheel_ok && steer_ok;
            ready = ctx.outputs_submitted;
        }

        if (enabled && !ready)
        {
            ctx.outputs_submitted = RequestEnabled(false);
            ctx.control = {};
            ResetControllers();
        }

        ctx.feedback.online = online;
        ctx.feedback.enabled = ready;
        if (!online)
        {
            ctx.feedback.velocity_x_m_s = 0.0f;
            ctx.feedback.velocity_y_m_s = 0.0f;
            ctx.feedback.angular_velocity_rad_s = 0.0f;
        }
        else
        {
            const float alpha = kChassisConfig.feedback_alpha;
            ctx.feedback.velocity_x_m_s += alpha * (measured.vx_m_s - ctx.feedback.velocity_x_m_s);
            ctx.feedback.velocity_y_m_s += alpha * (measured.vy_m_s - ctx.feedback.velocity_y_m_s);
            ctx.feedback.angular_velocity_rad_s +=
                alpha * (measured.wz_rad_s - ctx.feedback.angular_velocity_rad_s);
        }
    }

    if (++ctx.feedback_divider >= 10U)
    {
        ctx.feedback_divider = 0U;
        ctx.feedback_publisher.Publish(ctx.feedback);
    }
}
```

</details>

## 最简使用例程：生成直行或零力命令

<details>
<summary>展开：明确的 if/else 生成直行命令</summary>

此函数只构造命令，不新建 Topic 发布者，也不直接操作电机。
它可用于上层输入映射的教学参考；应在已有 Input/RobotCmd 仲裁路径中使用返回值，
保留遥控许可和来源选择。不要在底盘 Update 内调用它覆盖收到的真实命令。

```cpp
ChassisCmd MakeChassisExampleCommand(bool allow_motion)
{
    ChassisCmd command; // 默认字段为零、模式 ZERO_FORCE，异常时不沿用运动目标。
    if (allow_motion) // 上层已确认运动许可时，才构造直行需求。
    {
        command.mode = ChassisMode::NO_FOLLOW;
        command.velocity_x_m_s = 0.2f; // 示例线速度 m/s，实际“向前”方向须核对车体坐标。
        command.velocity_y_m_s = 0.0f;
        command.angular_velocity_rad_s = 0.0f;
    }
    else
    {
        command.mode = ChassisMode::ZERO_FORCE; // 零力停止，不维持主动舵角保持。
    }
    return command;
}
```

这不是控制环参数整定示例。应用收到新鲜命令后，现有运动学与驱动负责转换和执行。
若只测试行走速度目标为零但需要舵角保持，可在许可成立时使用 NO_FOLLOW 加零速度，
其行为与 ZERO_FORCE 不同。目标数值不变时上层也要每 10 ms 刷新，以满足 100 ms 时效。

</details>

## 四麦轮底盘完整实现例程

下面按函数给出基于当前框架的完整 `Chassis.cpp`，使用四台达妙 DM3519、现有 Topic 和达妙速度模式。各段依次组合即可组成文件；只作教学示例，生产代码仍为四舵轮。例程也由 CMake 选择是否编入，文件内部不再判断 CHASSIS 宏。

混合符号参考老步兵，采用 45°麦轮的几何转换：车体 m/s 与 rad/s 先换算为轮轴 rad/s。
轮序与电机逻辑正向需满足代码中的混合矩阵；半径和半长/半宽按实际机构配置；本例假设电机输出轴直接驱动轮轴。
沿用 Chassis_Config 的几何参数，不使用 DJI PID、舵角偏置或舵向设备。
电机端提前设为速度模式，配置节点 ID 1～4、反馈 ID 0x60～0x63；反馈量程 12.5 rad、30 rad/s、10 N·m 仅为示例，必须与电机端一致。
`Init(...SPEED...)` 不会自动切换电机端模式；速度闭环由电机端执行。
例程任一轮掉线时撤销四轮输出，恢复且命令仍新鲜时继续当前目标；未加入加速度规划。

<details>
<summary>1. 头文件与私有状态</summary>

```cpp
#include "Chassis.hpp"
#include "Chassis_Config.hpp"
#include "board_config.h"
#include "message_center.h"
#include <cmath>
#include "dmmotor.h"

namespace
{
ChassisCmd command;
ChassisFeedback feedback;
uint8_t feedback_divider = 0U;
Class_DMMotor wheel_motor[4];
Struct_DMMotor_Snapshot snapshot[4];
bool registered[4] = {false, false, false, false};
bool initialized = false;
const float wheel_speed_max_rad_s = 30.0f; // 轮轴速度上限，需与电机量程和机构能力匹配。
const uint8_t motor_id[4] = {1U, 2U, 3U, 4U};
const uint16_t feedback_id[4] = {0x60U, 0x61U, 0x62U, 0x63U};
const bool motor_reverse[4] = {false, false, false, false}; // 按混合矩阵核对每个轮子的逻辑正向。
```

</details>

<details>
<summary>2. PrepareControl()：命令时效与四轮掉线保护</summary>

```cpp
bool PrepareControl(bool command_valid)
{
    bool safe = true;
    if (!initialized) // 设备初始化失败时，不进行正常控制。
    {
        safe = false;
    }
    if (!command_valid) // 命令未发布或超过 100 ms，禁止沿用旧目标。
    {
        safe = false;
    }
    if (command.mode == ChassisMode::ZERO_FORCE) // 零力模式停止主动输出。
    {
        safe = false;
    }
    if (!std::isfinite(command.velocity_x_m_s)) // 无效 X 速度不能进入轮速混合。
    {
        safe = false;
    }
    if (!std::isfinite(command.velocity_y_m_s)) // 无效 Y 速度不能进入轮速混合。
    {
        safe = false;
    }
    if (!std::isfinite(command.angular_velocity_rad_s)) // 无效旋转速度不能进入轮速混合。
    {
        safe = false;
    }
    for (int index = 0; index < 4; index++)
    {
        snapshot[index] = wheel_motor[index].GetFeedbackSnapshot();
        if (!snapshot[index].online || snapshot[index].fault) // 任一轮掉线或协议故障即停四轮。
        {
            safe = false;
        }
    }
    if (!safe) // 所有禁用原因在这里统一撤销输出许可。
    {
        for (int index = 0; index < 4; index++)
        {
            if (registered[index]) // 部分初始化失败时也撤销已注册电机的输出许可。
            {
                (void) wheel_motor[index].RequestEnabled(false);
            }
        }
        return false;
    }
    bool ready = true;
    for (int index = 0; index < 4; index++)
    {
        (void) wheel_motor[index].RequestEnabled(true); // 只表达期望使能；协议确认由反馈判断。
        snapshot[index] = wheel_motor[index].GetFeedbackSnapshot();
        if (!snapshot[index].ready) // 等待全部电机确认使能，不阻塞，也不提前提交运动目标。
        {
            ready = false;
        }
    }
    if (!ready) // 部分轮已使能时维持零速度，等待其余轮就绪。
    {
        for (int index = 0; index < 4; index++)
        {
            (void) wheel_motor[index].SetSpeed(0.0f);
        }
        return false;
    }
    return true;
}
```

</details>

<details>
<summary>3. Control()：四麦轮解算和速度提交</summary>

```cpp
void Control()
{
    const float radius_m = kChassisConfig.wheel_radius_m;
    const float lever_m = kChassisConfig.half_length_m + kChassisConfig.half_width_m;
    float x = command.velocity_x_m_s / radius_m; // 平移 m/s 转为轮速贡献 rad/s。
    float y = command.velocity_y_m_s / radius_m;
    float w = command.angular_velocity_rad_s * lever_m / radius_m; // 旋转贡献包含轮位置与半径。
    float wheel_speed[4];
    wheel_speed[0] = y + x + w;
    wheel_speed[1] = y - x + w;
    wheel_speed[2] = -y - x + w;
    wheel_speed[3] = x - y + w;
    for (int index = 0; index < 4; index++)
    {
        if (wheel_speed[index] > wheel_speed_max_rad_s) // 正向轮速超限时裁剪。
        {
            wheel_speed[index] = wheel_speed_max_rad_s;
        }
        else if (wheel_speed[index] < -wheel_speed_max_rad_s) // 反向轮速超限时保留方向并裁剪。
        {
            wheel_speed[index] = -wheel_speed_max_rad_s;
        }
    }
    bool submitted = true;
    for (int index = 0; index < 4; index++)
    {
        if (!wheel_motor[index].SetSpeed(wheel_speed[index])) // 任一目标未被软件周期槽接受，本周期撤销四轮许可。
        {
            submitted = false;
        }
    }
    if (!submitted) // 提交不是执行确认；失败时用失能路径覆盖已有运动目标。
    {
        for (int index = 0; index < 4; index++)
        {
            (void) wheel_motor[index].RequestEnabled(false);
        }
    }
}
```

</details>

<details>
<summary>4. PublishFeedback()：配套速度反解</summary>

```cpp
void PublishFeedback(bool allowed)
{
    ChassisFeedback next;
    bool online = true;
    bool ready = true;
    float q[4];
    for (int index = 0; index < 4; index++)
    {
        snapshot[index] = wheel_motor[index].GetFeedbackSnapshot();
        q[index] = snapshot[index].feedback.velocity; // 电机反馈 rad/s，本例假设电机输出轴直接驱动轮轴。
        if (!snapshot[index].online) // 反馈反解只使用全部在线的四轮数据。
        {
            online = false;
        }
        if (!snapshot[index].ready) // 任一轮不 ready，整车反馈不宣称已使能。
        {
            ready = false;
        }
    }
    next.online = online;
    next.enabled = false;
    if (allowed) // 运行许可与设备 ready 必须同时成立。
    {
        next.enabled = ready;
    }
    if (online) // 用与 Control 配套的逆矩阵估算车体速度，不能套用四舵轮反解。
    {
        const float radius_m = kChassisConfig.wheel_radius_m;
        const float lever_m = kChassisConfig.half_length_m + kChassisConfig.half_width_m;
        next.velocity_x_m_s = (q[0] - q[1] - q[2] + q[3]) * radius_m * 0.25f;
        next.velocity_y_m_s = (q[0] + q[1] - q[2] - q[3]) * radius_m * 0.25f;
        next.angular_velocity_rad_s = (q[0] + q[1] + q[2] + q[3]) * radius_m / (4.0f * lever_m);
    }
    feedback = next; // 不在线时速度保持默认零，但消费者仍必须检查 online。
    feedback_divider = feedback_divider + 1U;
    if (feedback_divider >= 10U) // 1 kHz 下每 10 ms 发布一次。
    {
        feedback_divider = 0U;
        MessageCenter::Chassis_Feedback_Topic.Publish(feedback);
    }
}
} // namespace
```

</details>

<details>
<summary>5. Chassis_Init()：四台 DM3519 注册</summary>

```cpp
bool Chassis_Init(void)
{
    if (!std::isfinite(kChassisConfig.wheel_radius_m)) // 半径用于除法，必须为有限值。
    {
        return false;
    }
    if (kChassisConfig.wheel_radius_m <= 0.0f) // 半径必须为正，不能带入零或负几何尺度。
    {
        return false;
    }
    const float lever_m = kChassisConfig.half_length_m + kChassisConfig.half_width_m;
    if (!std::isfinite(lever_m)) // 反馈旋转反解要求有限的几何杠杆臂。
    {
        return false;
    }
    if (lever_m <= 0.0f) // 杠杆臂用于反解分母，必须为正。
    {
        return false;
    }
    initialized = false;
    for (int index = 0; index < 4; index++)
    {
        registered[index] = wheel_motor[index].Init(
            BoardConfig_Get().chassis_wheel_bus, motor_id[index], feedback_id[index],
            Enum_DMMotor_Mode::SPEED, motor_reverse[index], 12.5f, 30.0f, 10.0f); // 协议反馈量程须与各 DM3519 电机端设置一致。
        if (!registered[index]) // 注册失败时停止已经注册的成员。
        {
            for (int previous = 0; previous < index; previous++)
            {
                (void) wheel_motor[previous].RequestEnabled(false);
            }
            return false;
        }
        (void) wheel_motor[index].RequestEnabled(false);
    }
    initialized = true;
    return true;
}
```

</details>

<details>
<summary>6. Chassis_Update()：主逻辑入口</summary>

```cpp
void Chassis_Update(void)
{
    ChassisCmd received;
    bool command_valid = MessageCenter::Chassis_Command_Topic.ReadFresh(received, 100000U); // 单位 us，上层持续刷新目标。
    if (command_valid) // 使用本周期读到的新鲜命令。
    {
        command = received;
    }
    else
    {
        ChassisCmd stopped;
        command = stopped;
    }
    const bool allowed = PrepareControl(command_valid);
    if (allowed) // 通过集中运行许可后，主逻辑只负责轮速解算与提交。
    {
        Control();
    }
    PublishFeedback(allowed);
}
```

</details>

仍由现有 ControlTask 每 1 ms 调用，命令每 10 ms 刷新，反馈 100 Hz 发布。
需要实际采用此例程时，核对轮序、接线和电机端速度环参数；前向裁剪会改变组合比例，反馈是轮速运动学估计。
达妙每台电机独立提交目标，节点 ID、速度模式控制 ID 和反馈 ID 不得与其他设备冲突。
现有 100 Hz StatusTask 必须继续调用 `Class_DMMotor::ServiceAll()`，负责使能与安全目标补交。
若用于 ChassisBoard，需在根 CMake 为该板型加入 `dmmotor.cpp`，并启用 `H7_HAS_DM_MOTOR`，当前 ChassisBoard 默认不编译达妙驱动。

## 移植与验证顺序

1. 核对板型、两组总线、电机编号和报文槽：行走 M3508（`0x200` / 反馈 `0x201~0x204`）与舵向 GM6020 电流模式（`0x1FE` / 反馈 `0x205~0x208`），确认 GM6020 电调已切至电流控制模式。
2. 核对轮序 `(LF, RF, LB, RB)`、传动比（`steer_gear_ratio == 1.0`）、轮半径和几何半长/半宽，确认反馈单位为输出轴 rad/rad/s。
3. 先核对 `wheel_reverse` 与 `steer_reverse`，再将各轮对准车体 `+X` 读取 GM6020 单圈角度填入 YAML 的 `steer_offset_deg`（度），确认无误后才将 `calibration_confirmed` 置为 `true`。
4. 架空低速验证直行、横移、旋转、±π/2 最短转向翻转、`cos³` 补偿、单轮换向零速制动、平移斜坡及收杆停车保舵。
5. 验证命令过期（>100 ms）、`ZERO_FORCE`、八台电机逐一掉线时的全组失能、提交失败复位，以及恢复首周期捕获当前舵角与反馈标志；实机检查零电流帧送达及车体惯性停止距离。

ChassisBoard 构建：

```sh
cmake --preset ChassisBoard
cmake --build --preset ChassisBoard
```

单板需要显式编入底盘应用：

```sh
cmake --preset SingleBoard -DH7_APP_CHASSIS=ON
cmake --build --preset SingleBoard
```

本地 CMake 缓存会保存选项，需要恢复默认时配置 `-DH7_APP_CHASSIS=OFF`。
构建成功不能证明方向、零位、PID、轮地接触和全车故障策略已经验证。
实机尚需检查 CAN 负载、8 电机反馈时效、限幅、轮胎滑移和实际控制周期。

相关约定见 [Application 指南](../README.md)、
[Message Center](../../System/MessageCenter/README.md) 与
[DJI 驱动](../../Device/Peripheral/Motor/DJImotor/dji_motor.md)。
