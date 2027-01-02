# Input 输入适配与仲裁指南

Input 将设备解析结果转换为 SI 命令，保存固定来源状态，再由 SourceArbitration 选择本周期目标。
RobotCmd 根据仲裁结果发布命令；Input 不直接控制电机，不另建消息总线。
SingleBoard 和 GimbalBoard 默认使用 UART5 S.BUS 控制底盘，可选 WFLY 映射。
GimbalBoard 另可启用 [图传键鼠](#图传键鼠) 控制底盘与云台。独立 Vtm 来源保留提交接口；`Vision/vision_input.{h,cpp}` 提供与具体通信协议解耦的视觉输入适配骨架（默认未绑定硬件协议）。

启用[哨兵 A2](../../System/Transport/README.md#哨兵-a2) 时，云台可从板间回传读取 WFLY，底盘使用 `SentinelKeyboard_Update` 代替本地图传消费者。板间帧只提供输入快照，两端独立判断时效和解锁许可，继续由 RobotCmd 仲裁并发布。

## 文件与职责

| 文件 | 负责什么 | 移植时处理什么 |
| --- | --- | --- |
| [Remote/remote_input.hpp](Remote/remote_input.hpp) / [Remote/remote_input.cpp](Remote/remote_input.cpp) | S.BUS 初始化、帧健康判断、回中解锁与策略调用 | 接收器接口与恢复条件 |
| [策略接口](Core/input_policy.hpp) / [默认实现](Core/default_input_policy.cpp) | 计算遥控目标、选择控制来源、限制机构许可 | 项目复制后修改通道、方向、死区和模式 |
| [Keyboard/keyboard_input.hpp](Keyboard/keyboard_input.hpp) / [Keyboard/keyboard_input.cpp](Keyboard/keyboard_input.cpp) | 消费图传批次、检查恢复条件、生成鼠标角目标 | 反馈时效、姿态坐标和鼠标参数 |
| [Keyboard/keyboard_controls.hpp](Keyboard/keyboard_controls.hpp) | 键位、按键边沿和底盘目标 | 方向、速度档和自转键 |
| [Vision/vision_input.hpp](Vision/vision_input.hpp) / [Vision/vision_input.cpp](Vision/vision_input.cpp) | 视觉输入适配骨架：校验并归一化 `VisionInputSnapshot` 后提交 `InputState`（默认不绑定硬件协议） | 下游轮询 `Device/Peripheral/Vision/` 快照、坐标符号转换与可选平滑 |
| [Core/input_state.hpp](Core/input_state.hpp) / [Core/input_state.cpp](Core/input_state.cpp) | 固定来源数据、选择状态和统一时间 | 新输入提交位置、完整命令、有效性与接收时戳 |
| [Core/source_arbitration.hpp](Core/source_arbitration.hpp) / [Core/source_arbitration.cpp](Core/source_arbitration.cpp) | Remote 许可、选源、时效、命令合法性和 Vision 覆盖 | 来源策略、门限和新字段校验 |

协议解析归 [S.BUS Device](../../Device/Peripheral/Remote/sbus.h)、[图传 Device](../../Device/Peripheral/Referee/README.md) 与 BSP。
命令发布归 [RobotCmd](../RobotCmd/README.md)，机构算法归 Gimbal/Chassis/Shoot。
整体调度见 [Application 指南](../README.md)。

## 任务顺序和并发约定

启动顺序为 RobotCmd_Init → RemoteInput_Init → VisionInput_Init → 机构初始化。
RemoteInput_Init 清空 InputState，设置本地时间，本地接收时按清单绑定 S.BUS，回传接收时跳过串口初始化；初始化失败保持未解锁。

```text
UART/DMA → S.BUS 完整帧快照、VTM 键鼠队列
  → ControlTask：RemoteInput_Update（设置本周期时间、更新 Remote）
  → KeyboardInput_Update（仅在云台板启用键鼠时执行）
  → VisionInput_Update（默认提交无效占位，下游可在此绑定视觉驱动快照）
  → RobotCmd_Update：InputState_Read → SourceArbitration_Resolve
  → 各机构 Update
```

新增输入适配应放在 RemoteInput_Update 后、RobotCmd_Update 前。
InputState 是一个静态结构体，没有锁或临界区；所有读写和选择接口必须在同一 ControlTask 上下文调用。
不要从 ISR 或另一个任务直接 Submit。异步解析器应先提供同步完整快照，再由 ControlTask 转换和提交。

`now_ms` 与 `received_ms` 使用本地 HAL_GetTick 毫秒时基；不能把协议中的远端未同步时间直接写入。
接收时戳应保留实际新帧到达时间，不要在每次 Update 时给旧帧重新盖时间戳。
若替换 RemoteInput，仍需每周期调用 InputState_SetTime，避免仲裁时钟停在旧值。

## 项目输入策略

通过 [QYG 切换输入策略](../../../docs/QYG_GUIDE.md#切换输入策略) 创建项目副本。只修改副本中的
`InputPolicy_Map(const RemoteControls&)`，保留接收机、输入仲裁与 RobotCmd 发布链。
每次输入健康且已解锁时调用一次。函数须有界、无阻塞，不直接发布消息或访问设备。
同一接收帧可能跨多个周期复用，不能把调用次数当成新帧数。

- `controls.channels[0..15]` 为已减去中点的 CH1～CH16。WFLY 还提供左摇杆与两个左旋钮的解码值。
- `mapping.chassis`、`mapping.gimbal`、`mapping.shoot` 给出遥控模式的连续目标，仍须满足下方的单位和合法性检查。
- 指定 `mapping.source` 可选择 Remote、Keyboard 或 Vtm，同时用 `vision_enabled` 选择是否叠加视觉目标。
  留空时沿用已有选源和视觉开关。输入来源需另行接入，未收到所选来源的新鲜数据时保持失能。
- `permissions.chassis`、`permissions.gimbal`、`permissions.shoot` 默认均为 true，表示不额外限制。
  设为 false 会在选源和视觉叠加后强制对应机构进入安全状态。撤销底盘许可立即刷新命令。
  撤销发射许可还会清空旧事件并拒绝新事件。其他机构可继续工作。
- `mapping.stop = true` 额外触发整车停机，恢复仍须重新通过回中解锁。
  启用键鼠时的 CH5 低档停机、failsafe、帧时效和回中条件由框架维护。
  丢帧容忍期间保留上次健康帧的映射、选源与许可，不运行新策略。

例如，在项目副本返回前添加下行，让 CH8 低档只禁止底盘。实车前核对开关方向，重新验证回中和失联行为。

```cpp
mapping.permissions.chassis = controls.channels[7] >= -100;
```

## 默认 S.BUS 映射

通道数组为零基索引，代码中的 index 0 对应遥控 CH1。

| 通道 | 索引 | 当前用途 |
| --- | --- | --- |
| CH2 | 1 | X 平移，正号映射 |
| CH1 | 0 | Y 平移，映射时取负号 |
| CH7 | 6 | 速度档，映射到 0～1 并缩放平移/旋转目标 |
| CH10 | 9 | 只有负半轴参与手动旋转，正半轴不生成旋转目标 |
| CH1～CH4 | 0～3 | 解锁回中检查，不表示这四个通道都已映射控制 |

Axis 将中心化通道值除以 784，裁剪到 [-1,1]，在归一化值 (-0.04,0.04) 内置零。
平移最大绝对值为 0.5 m/s，旋转为 1 rad/s，由 input_state.hpp 的常量限定。
任一底盘速度非零时使用 NO_FOLLOW，否则保持默认 ZERO_FORCE。
CH5 跟随模式、云台角度和发射按钮当前均未接入；提交的 Remote 云台默认为 DISABLED，Shoot 默认为 OFF。
修改映射时同步核对车体坐标、遥控方向和 Application 对模式的实际支持。

### 帧健康与解锁

健康条件为接收器初始化成功、取得完整帧、帧年龄不超过 50 ms，且 frame_lost/failsafe 均未置位。
已解锁后，若持续收到新鲜且仅标记 frame_lost 的帧，沿用上一健康命令和选源，最多保留至健康帧年龄 200 ms。
仲裁使用当前接收帧时间，丢帧不刷新健康帧时间。启用键鼠时 CH5 低档仍立即停机。
其余不健康情况（含断流超过 50 ms、failsafe、保留超时）立即取消 armed、重置恢复计时并提交无效 Remote 状态。
尚未解锁时 CH1～CH4 必须在 ±50 原始单位内，健康且回中持续 200 ms 后才提交有效命令。
未回中或再次失联都会重新计时；已解锁后不再要求持续回中。
CH10 不参与解锁回中检查，因为当前旧遥控上它是偏置开关。

## 可选 WFLY 底盘映射

清单中 `peripherals.remote.protocol: wfly` 或板间接收 `A2RemoteChannels` 时，QYG 生成 `H7_REMOTE_WFLY=1`。
启用步骤、接线、全部设备字段和协议依据见 [WFLY 接收机指南](../../Device/Peripheral/Remote/README.md#wfly-接入与协议依据)。
本地接收时对清单指定的 UART 调用一次 `SBUS_Init`，通过 `WFLY_ReadLatest()` 获取语义快照。A2 回传使用相同的解码规则。

| 控件 / 通道 | 底盘命令 |
| --- | --- |
| 左摇杆 Y / CH2 | `vx = left_remote_y × gear × 0.5 m/s`，原始通道增加时 vx 为负 |
| 左摇杆 X / CH4 | `vy = -left_remote_x × gear × 0.5 m/s`，原始通道增加时 vy 为负 |
| 上左旋钮 / CH9 | `gear = knob_up_left / 2`，范围 [0,1]，中点 0.5，只缩放平移 |
| 下左旋钮 / CH15 | `wz = knob_down_left × 1 rad/s`，支持正负旋转，不随 gear 缩放 |

轴统一以中点 1024、半量程 671 归一化并限幅到 [-1,1]；输入适配再在 (-0.04,0.04) 内置零。
使用底盘坐标系，不按云台朝向旋转平移目标。任一速度非零时为 NO_FOLLOW，否则为 ZERO_FORCE。
上左旋钮调到最低只关闭平移比例，不取消 CH15 的旋转命令。

丢帧容忍和恢复规则见[帧健康与解锁](#帧健康与解锁)。
WFLY 的回中检查为 CH1～CH4 **及 CH15**，均须在原始中点 1024 ±50 范围内；其他旋钮与开关不参与解锁。
接收时戳直接沿用 `state.sbus.timestamp_ms`，反复读取同一快照不延长许可。
遥控档云台固定 DISABLED、发射固定 OFF。两种遥控映射共用下述可选 CH5 选源逻辑。

## 图传键鼠

本地键鼠在清单 `apps` 中启用 `KeyboardInput`，需要云台实现、IMU 和 VTM。
接收 `A2Keyboard` 的板端使用板间输入，不能同时启用本地键鼠。以下为默认策略的映射。

System_Init 负责初始化 VTM。KeyboardInput 是 `VTMTakeKeyboardBatch` 的唯一消费者，
只使用传统图传 `0x0304` 帧。其他图传帧不会延长键鼠许可。

| CH5 中心化值 | 行为 |
| --- | --- |
| 低档，低于 −100 | 停机并复位解锁计时 |
| 中档，−100 至 100 | 使用所选遥控映射 |
| 高档，高于 100 | 选择键鼠，仍要求遥控许可有效 |

遥控许可遵循[帧健康与解锁](#帧健康与解锁)，丢帧期间不切换到键鼠。
键鼠超过 100 ms 无新帧或接收队列溢出也会停机，保持原选源。切入键鼠和故障恢复时丢弃旧批次，
等新帧确认 WASD、Q、E 都已松开，随后才接受新动作。鼠标位移按帧消费一次。

| 操作 | 默认行为 |
| --- | --- |
| W / S、A / D | 底盘坐标前后、左右移动，W 为 +X，A 为 +Y。反向抵消，斜向归一化 |
| 无修饰键、Shift、Ctrl | 平移速度分别为 0.25、0.5、0.1 m/s |
| Q / E 点按 | +1 / −1 rad/s 自转。再按同方向或两键同时按下取消 |
| Ctrl + Shift | 底盘零力矩并取消自转，云台仍可操作 |
| 鼠标 X / Y | 调整 INS 坐标下的 Yaw / Pitch 角目标。鼠标按键、滚轮和发射未绑定 |

底盘反馈超过 100 ms、离线或未使能时清除自转，发零速 NO_FOLLOW 请求使能（Ctrl + Shift 除外）。
反馈恢复后也要先松开运动键。云台要求 10 ms 内的有效 INS 姿态，先用 LOCK 请求使能，
就绪时捕获当前姿态，之后用 IMU 模式接收新位移。Yaw 按 35 ms 时间常数平滑，
Yaw / Pitch 相对实测角的偏差分别限制在 ±0.3 / ±0.15 rad，机械限位由 Gimbal 执行。

[robot_params.yaml](../../../Config/robot_params.yaml) 的 `keyboard` 表设置普通和慢速比例、鼠标灵敏度。
默认 X 为 −0.0005 rad/count，Y 为 +0.0003 rad/count。上车前核对 CH5 档位、方向、量程和失联保护。

## InputState 接口

| 接口 | 行为与使用时机 |
| --- | --- |
| InputState_Reset | 清空四份输入与选择状态，默认选择 Remote、禁用 Vision；启动时调用 |
| InputState_SetTime | 设置本周期仲裁时间，单位 ms |
| InputState_SetPermissions | RemoteInput 提交最近一次健康映射的机构许可 |
| InputState_SubmitRemote | 复制完整 Remote 命令和有效性；没有附加校验 |
| InputState_SubmitVtm | 复制完整 VTM 状态；提交不会自动切换来源 |
| InputState_SubmitKeyboard | 复制完整键鼠状态；提交不会自动切换来源 |
| InputState_SubmitVision | 复制绝对 INS 瞄准角；不提供底盘或发射目标 |
| InputState_Select | 接受 Remote/Vtm/Keyboard，非法枚举被忽略；控制来源或 Vision 开关变化会更新 selected_at_ms |
| InputState_Read | 按值返回当前完整结构，不消费、不进行仲裁或时效校验 |

ControlInput 同时包含 chassis、gimbal、shoot、received_ms 和 valid，提交是整体覆盖，不是字段合并。
即使只接入一种机构，也要为其他命令明确提供安全默认值。
VisionAimInput 的 yaw/pitch 为 INS 坐标系绝对 rad，不是像素偏移或相对角速度。
原始 degree、像素或摇杆量应在输入适配边界完成单位/坐标转换。

## 来源仲裁规则

SourceArbitration_Resolve 是纯决策入口，不修改 InputState、不发布 Topic、不访问设备。
默认结果 armed=false，机构命令均为安全默认值。

1. Remote 必须 valid、年龄不超过 50 ms 且命令合法；VTM/键鼠不能绕过 Remote 安全许可。
2. selected 只能是 Remote/Vtm/Keyboard，读取被选中的完整 ControlInput。
3. 选中 Remote 的时效为 50 ms，VTM/Keyboard 为 100 ms；接收时戳不得早于 selected_at_ms。
4. 选中输入失效时保持安全结果，不自动退回其他来源。
5. 条件通过后复制三类命令并设置 armed=true，再处理可选 Vision 云台覆盖。

CommandValid 校验所有命令枚举及数值有限性，底盘平移/旋转还检查上述 0.5 m/s、1 rad/s 边界。
当前没有为云台角目标/速度或 Shoot 速度/射速设置额外数值上限；机械限位与机构控制约束仍需由应用处理。
扩展消息字段或枚举时须同步校验，否则新字段可能绕过边界或新模式被拒绝。

Fresh 用 uint32_t 毫秒差判断年龄，门限相等仍有效；AtOrAfter 用无符号差判断切源先后，
比较跨度须小于半个 uint32_t 计数周期。两个时戳必须处于同一本地时基。
来源或 Vision 开关变化都会建立新的时间边界，需要收到不早于该时刻的选中输入。
反复选择相同来源和相同 Vision 开关不会重置边界。

### Vision 覆盖

仅 vision_enabled=true 且选中命令的云台未 DISABLED 时处理视觉目标。
Vision 必须 valid、年龄不超过 100 ms、不早于切源时刻，且两轴角度有限。
通过后云台切 IMU 并使用视觉绝对角，速度前馈清零；失败时云台切 LOCK，其他机构仍使用选中来源目标。
开启 Vision 不会解锁失效 Remote，也不会给已 DISABLED 的云台自动授予控制许可。

## Vision 接入例程

<details>
<summary>提交 Vision 绝对角：不直接发布云台命令</summary>

```cpp
void VisionInput_Update(void)
{
    VisionInputSnapshot snapshot{};
    // 从 Device/Peripheral/Vision/ 读取最新同步快照并转换到本板 INS 坐标系（rad，本地 HAL_GetTick ms）。
    if (packet_valid)
    {
        snapshot.yaw_angle_rad = yaw_rad;
        snapshot.pitch_angle_rad = pitch_rad;
        snapshot.received_ms = received_ms;
        snapshot.valid = true;
    }
    VisionInput_Submit(snapshot); // 内部完成 finite 检查、yaw 归一化并调用 InputState_SubmitVision()。
}
```

开启视觉时由显式模式切换调用 InputState_Select(当前来源, true, now_ms)。
选中来源必须先提供非 DISABLED 的云台命令；当前 Remote 默认禁用云台，需要先补充遥控映射。

</details>

## 重新开发的修改位置与验证

增加云台/发射遥控映射时，在项目策略返回的 InputMapping 中填写相应命令。
连续 Shoot 状态写入 shoot，单发按钮边沿使用 RobotCmd 的事件流程；不能用每周期 ON 代替单发事件。
事件提交需与本周期仲裁许可、切源清队列顺序协调，具体见 [RobotCmd](../RobotCmd/README.md)
和 [Shoot](../Shoot/README.md)。

新增协议输入时保留“Device 解析 → 同步快照 → 输入适配转换 → Submit → 仲裁”的分层。
新增源文件和 include 在根 CMake 显式注册，检查 SingleBoard/GimbalBoard 的源码选择。
InputState_Reset 会清空全部来源，不应在某个来源临时失联时反复调用，失联只提交该来源无效状态。

验证应覆盖初始化失败、S.BUS 帧丢失/failsafe、50 ms 门限、200 ms 回中解锁、
通道方向/死区/速度档、切源前旧包被拒、选中来源失效不回退、Vision 失效 LOCK，
以及 Remote 失效时三个机构最终收到安全命令。WFLY 还需核对 CH15 回中、全通道语义、
底盘方向/限幅、实际 RobotCmd 输出和射击事件清理。
纯文档修改核对内容和链接；输入行为变更构建当前选中的板型和配置，并实测遥控失联与恢复。
