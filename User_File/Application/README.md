# Application 层开发指南

Application 层描述机器人“要做什么”，按机械功能组织 Gimbal、Chassis、Shoot 和命令
所有者 RobotCmd。FreeRTOS Task 只负责调度；设备协议、总线缓冲和 HAL 细节分别属于
Device 与 BSP。

本文单独维护应用架构，不把具体机器人控制逻辑混入 BSP 总览。

## 物理单位

Application、Algorithm、Message Center 和 Transport 的物理量统一使用 SI：角度
`rad`、角速度 `rad/s`、线速度 `m/s`、转矩 `N·m`。时间接口保留明确的 `s/ms/us`
后缀。机械标定表可用角度书写，但必须在常量定义处通过 `DegToRad()` 转成 rad；
调试显示和外部协议可保留 degree，进入控制链前须转换。DJI 的编码器、RPM、原始
电流和 CAN 指令仍按设备协议处理；Application 仅使用输出侧 rad/rad/s 反馈。

## 1. 分层边界

Application 可以：

- 保存控制目标、反馈缓存和必要的应用状态。
- 组合 PID、轨迹、滤波等算法。
- 初始化并直接控制自己拥有的 Device。
- 通过 Message Center 与同级 Application 交换状态、命令和事件。

Application 不应：

- 直接管理 DMA 缓冲、HAL Handle 或中断注册。
- 解析底层 CAN/UART/SPI 协议帧。
- 创建另一套消息总线或用字符串查找 Topic。
- 把设备在线检测迁入应用消息中心。
- 维护电机协议重试、退避或 CAN 发送细节。
- 每周期逐个判断电机掉线并手动清零；基础 fail-safe 属于 Device，快照用于反馈及必要的功能策略。
- 在多个模块中争用同一电机或同一命令所有权。

安全职责为：合法反馈由 Device 校验并 Feed，Daemon 判断在线状态，Device 自动安全化输出，
App 决定功能许可、目标和恢复策略。StatusTask 在 CheckAll 后调用电机 ServiceAll，
设备基础保护不依赖 App 持续调用控制接口。完整时序见 [Daemon 文档](../System/Daemon/README.md#安全职责与调度)。

## 2. 当前目录

| 模块 | 职责 | 拥有/调用的主要对象 |
| --- | --- | --- |
| `RobotCmd` | 命令唯一所有者和发布者；输入互锁失效时立即发布安全目标 | Output、ShootEvent FIFO、反馈 Topic getter |
| `Gimbal` | 云台模式、目标角/速度、五参数控制和反馈 | 两轴 MitAxis、Yaw PID、INS Topic |
| `Chassis` | 四舵轮运动学、最短转向和电机目标 | 8 个 DJI 电机及电机组 |
| `Shoot` | 摩擦轮、拨弹连续模式和离散射击动作 | 摩擦轮与拨弹盘驱动、ShootEvent FIFO |
| [`Diagnostics`](../System/Transport/README.md#诊断模块) | 控制心跳、输入状态、电机离线位图与可选的诊断闪码 | ControlTask、WS2812、可选 A2 链路 |
| [`BlackBox`](BlackBox/README.md) | 车载循环记录、故障冻结与按页读出，默认关闭 | ControlTask、StorageTask、W25Q64JV |
| [`BuzzerMusic`](../../docs/QYG_GUIDE.md#蜂鸣器开机音乐) | 初始化结束后播放一次开机音乐，默认关闭 | BSP_Buzzer、TIM1msTask |
| `ClientUI` | 可选 HUD、本板显示快照与非阻塞刷新；默认关闭 | Client_UI_State_Topic、Referee 非阻塞绘图接口 |
| `Input` | S.BUS 与可选图传键鼠适配、输入状态与仲裁 | RemoteInput、KeyboardInput、InputState |
| `PowerControl` | 1～4 个电机的功率预测、统一力矩限幅和可选在线辨识；当前为可调用模块 | Class_RLS，不拥有 Device |

键鼠、云台、发射、底盘与 ClientUI 的参数统一维护在 [Config/robot_params.yaml](../../Config/robot_params.yaml)，见[配置与调参](#配置与调参)。
运行状态和设备实例由各自 `.cpp` 内的私有 Context 持有。BoardConfig 只提供总线等硬件
资源，不存机构参数。Gimbal 的状态根据当前命令、INS 和电机快照计算。
`Input` 负责遥控与键鼠适配、输入状态和来源仲裁；设备协议仍由 Device/BSP 处理。
接口、通道映射与来源接入例程见 [Input 开发指南](Input/README.md)。

功能模块、电机驱动和硬件绑定统一通过 `Config/modules/*.yaml` 清单和 QYG 命令组合，见 [QYG 使用手册](../../docs/QYG_GUIDE.md)。
默认自动调度下，关闭模块时 QYG 从生成的源码列表、`Control_Task` 初始化与周期调用中一并排除该模块。未选择任何 `Shoot.v1` 实现时，`RobotCmd_Init(..., false)` 拒绝射击事件。
本地应用关闭且无远端发布者时，对应反馈 getter 返回 false，保持调用者对象不变。
板内命令通过 `LocalPublisher` 进入 Message Center，配置了 `peripherals.board_transport.send: [ChassisCmd]` 时通过 `RemotePublisher` 进入固定 CAN Transport。

### 模块登记

内置描述在 [Builtin](Builtin/) 下，项目描述在 [Custom](Custom/) 下。每个应用使用
`<名称>/module.yaml`。新增普通应用时，把源码、入口头和描述放在同一目录，运行 `qyg sync`。
两个目录共享名称空间、资源检查、调度入口和参数生成规则。普通应用可在两个目录之间整目录迁移，
原有 `custom_<小写名称>` 参数节保留。不得让同一应用同时存在于两个目录。

采用专用任务入口的内置应用保留各自的源码位置和任务调用。它们的 `sources` 相对于原应用目录，
例如 [Gimbal 描述](Builtin/Gimbal/module.yaml) 对应 [Gimbal 源码](Gimbal/)，
KeyboardInput 对应 `Input/Keyboard/`。专用任务的依赖、反馈、曲谱及 DJI 分组由描述声明。
蜂鸣器仍由原 1 ms 任务更新，诊断仍保留跨任务调用。新增普通应用直接使用下方 control 约定。

内置 Gimbal、Chassis、Shoot 支持[复制为项目实现](../../docs/QYG_GUIDE.md#复制内置应用为项目实现)，副本保留公共接口并拥有独立源码和参数。

### 自定义应用

内置应用保留在 `Application/` 下，由框架注册。QYG 只在 `Application/Custom/<名称>/module.yaml` 发现自定义应用。
运行 `qyg new app Arm` 会在 `User_File/Application/Custom/Arm/` 生成 `Arm.hpp`、`Arm.cpp`、`Arm_Config.hpp` 和 `module.yaml`，不会覆盖已有目录。
已有自定义应用请将整个目录放进 `Custom/`，检查跨目录引用并运行 `qyg sync`。启停步骤见 [QYG 使用手册](../../docs/QYG_GUIDE.md#接入自定义应用)。

下面以需要 IMU 和一台关节电机的应用为例。空模板中的两项依赖默认为空列表。

```yaml
name: Arm
header: Arm.hpp
sources: [Arm.cpp]
requires:
  peripherals: [imu]
  motors: [arm_joint]
control:
  init: Arm_Init
  update: Arm_Update
  period_ms: 1
```

- `name` 与目录名一致，用英文字母开头，后续可用英文字母、数字和单下划线，末尾不能是下划线。避开 C++ 关键字和已注册模块名，名称冲突检查忽略大小写。
- `sources` 必填，逐项列出本目录或子目录下的 `.cpp`、`.c` 文件。`header` 默认是 `<名称>.hpp`，也可指定 `.h`。使用相对路径和正斜杠，目录与文件主名可用英文、数字、下划线和短横线。跨目录引用可从 `Application/` 开始写，例如 `#include "Custom/Arm/Arm.hpp"`。
- `requires` 可省略。`peripherals` 检查板级清单中已打开的 `imu`、`flash`、`adc`、`power`、`indicators`、`usb_debug`、`remote`、`referee`、`vtm`、`supercap` 或 `board_transport`。此项只检查配置，设备在线状态和输入许可仍需按现有接口判断。
- `motors` 列出本模块独占的电机角色。通过 `board_motors.h` 中的 `AppMotors::arm_joint()` 读取当前清单的绑定，默认使用同名电机。`BoardMotors::arm_joint()` 始终指向物理实例。不同应用不能占用同一电机或同一 DJI 发送帧，同一应用须将同帧电机统一组帧。QYG 不自动使能电机。
- `motor_constraints` 可按角色声明能力，例如 `arm_joint: {capabilities: [mit]}`。仅当应用已经适配相应驱动的初始化、反馈和输出时才使用能力约束。依赖特定驱动的应用继续声明 `driver`，按需限定 `models` 与 `control_mode`。见[清单绑定示例](../../docs/QYG_GUIDE.md#电机角色与能力)。
- `control` 可省略，默认入口为 `bool Arm_Init()` 和 `void Arm_Update()`，周期默认为 1 ms。入口是头文件声明的全局无参函数。启用后生成 `H7_APP_ARM=1`，关闭时不定义该宏。

使用默认自动调度时，未提供功能且未指定输入阶段的自定义应用按清单 `apps` 的先后顺序在内置机构之后初始化一次。返回 `false` 时跳过该应用的所有更新，其他应用继续运行。
初始化失败时，模块须自行保证已接入设备处于安全状态。初始化成功只表示可以进入更新流程，输出仍需经过功能许可、使能请求和驱动 `ready` 检查。
这类应用的周期更新在内置机构之后、`ClientUI_Capture()` 之前运行。`period_ms` 为 1～65535 的整数，按 1 ms 控制唤醒次数计数。
例如设为 5 时，在第 5、10、15 次唤醒时更新，不补跑错过的周期。复用 `Control_Task`，更新函数应有界、非阻塞且不动态分配内存。

#### 应用替换与输入阶段

用 `provides: [Chassis.v1]` 等声明替换内置实现。每个应用最多提供一个机构接口，清单中每个接口最多启用一个实现。
自动任务按云台、底盘、发射的固定顺序调度，每个实现均在 `application` 阶段以 1 ms 周期更新。
普通消费方可用 `requires: {capabilities: [Chassis.v1]}` 声明依赖，检查通过不会改变调度顺序。

| 接口 | 需要保留的行为 |
| --- | --- |
| `Gimbal.v1` | 自动引入 RobotCmd。实现[公共状态查询](Interfaces/GimbalStatus.hpp)，消费云台目标并发布反馈。键鼠仍需要 IMU、VTM 和云台实现 |
| `Chassis.v1` | 由本地 RobotCmd 或板间接收提供唯一的 ChassisCmd，按命令时效处理失能并发布 ChassisFeedback。板间反馈与本地反馈不能重复发布 |
| `Shoot.v1` | 自动引入 RobotCmd 并开放射击事件通道。消费持续命令与离散事件，保留失能和恢复时的旧事件清理，发布 ShootFeedback |

三个空模板均不访问硬件，初始化返回 `false`，自动任务跳过后续更新。云台模板的状态查询返回配置错误。
清单检查不会验证 C++ 业务逻辑或反馈时效，需另做编译、主机和实机验证。
自定义驱动可用 `dji_tx_groups` 按角色声明独立发送组，例如 `{摩擦轮组: [left, right], 拨弹组: [loader]}`。
同组需在同一总线共用一帧，两个组不能占用同一帧。未显式分组的电机仍由应用统一管理。

以下为自定义模块可选的约束片段。每项必须引用 `motors` 中的名称并指定 `driver`。
`models` 限 DJI 驱动，`control_mode` 可检查 DJI 或达妙模式。板级清单仍负责接线。

```yaml
requires:
  motors: [joint]
  motor_constraints:
    joint: {driver: DJIMotor, models: [GM6020], control_mode: CURRENT}
```

`qyg new app MyInput --template input` 生成 `control.phase: input` 的输入适配模板。
自动任务在已有输入适配之后、`RobotCmd_Update()` 之前按清单顺序更新，需要 RobotCmd。
新增来源仍需自行接入 InputState 和仲裁。默认阶段为 `application`。
手写任务须自行维护入口、顺序和初始化失败保护，切换实现不会修改手写源码。

#### 自定义应用参数

新模板的 `Arm_Config.hpp` 包含空的 `Struct_Arm_Config`。在结构体内添加 `float gain = 1.0f;`，保存后执行 `qyg sync`，即可在参数页编辑 `custom_arm.gain`。业务代码直接读 `kArmConfig.gain`。空结构体不产生 YAML 节。QYG 通过参数头文件中的 `#include "custom_arm_config_values.hpp"` 识别接入意图。旧应用即使已有同名结构体，也可继续独立管理参数。接入时使用以下格式。

```cpp
#pragma once

struct Struct_Arm_Config
{
    float gain = 1.0f;
};

#include "custom_arm_config_values.hpp"
inline constexpr auto kArmConfig = Make_Arm_Config();
```

参数节名为 `custom_` 加小写应用名，字段规则同下节。结构体的结束符 `};` 独占一行并顶格。所有清单共用项目内的参数定义，关闭应用会保留其参数。使用多个独立参数文件时，逐一执行 `qyg sync -m <清单名>`。删除或改名字段前先迁移对应 YAML 值，避免旧键触发校验错误。

### 配置与调参

日常调参只改 [robot_params.yaml](../../Config/robot_params.yaml)，保存后重新构建并烧录。
CMake 通过 [qyg.py](../../Tools/ConfigGen/qyg.py) 校验并在构建目录的 `generated/` 下生成
`*_config_values.hpp`。构建只读 YAML，控制板使用 C++ 编译期常量。

| YAML 节 | 字段与新增时的默认值 | 特殊约定 |
| --- | --- | --- |
| `keyboard` | [Input_Config.hpp](Input/Keyboard/Input_Config.hpp) | `0 < slow_scale <= normal_scale <= 1` |
| `gimbal` | [Gimbal_Config.hpp](Gimbal/Gimbal_Config.hpp) | 陀螺仪轴取 X、Y 或 Z，电机总线和 ID 由清单的 `motors` 绑定 |
| `shoot` | [Shoot_Config.hpp](Shoot/Shoot_Config.hpp) | 拨弹角、反转速度、角度环限速按 deg 或 deg/s 标定 |
| `chassis` | [Chassis_Config.hpp](Chassis/Chassis_Config.hpp) | 轮序为左前、右前、左后、右后，未标定时保持 `calibration_confirmed: false` |
| `client_ui` | [ClientUI_Config.hpp](ClientUI/ClientUI_Config.hpp) | 周期和有效期按字段注明的 ms 或 us 填写 |

新增普通参数时，在对应结构体内添加带字面量默认值的成员，例如 `float yaw_angle_kd = 0.15f;`。
支持 `float`、`bool`、`uint8_t`、`uint16_t`、`uint32_t`、`uint64_t`（沿用原配置的 2^53 上限）、
定长数组和既有嵌套配置。键鼠和 ClientUI 在各自的 `*Defaults` 命名空间中添加常量。
按照[环境与构建](../../README.md#环境与构建)安装后运行 `qyg sync`。已有 PyYAML 时也可直接在仓库根目录执行
`python Tools/ConfigGen/qyg.py sync`，然后在业务代码中读取该字段。

同步补充缺失字段并更新 [JSON Schema](../../Config/robot_params.schema.json)，保留现有调参值和注释。
日常检查与状态查询：

- `qyg check`：只读校验 YAML 参数、模块约束、Schema 一致性与当前模块清单，不会修改文件；错误包含文件、行列和字段路径，允许保留的安全默认状态（如 `chassis.calibration_confirmed: false`）以 `note` 提示。
- `qyg status [--build <构建目录>]`：显示项目根目录、YAML、Schema、当前模块清单、构建目录、Debug/Release 与生成头同步状态；多个构建目录共存时需用 `--build` 显式指定。
- 生成头文件通过 `#line` 将字段赋值映射回 `Config/robot_params.yaml` 对应行号，生成器自身代码段恢复到生成头文件位置，便于编译错误定位。

改名或删除字段时，请手动迁移旧键。未知键、重复键、类型错误、数组长度错误和缺项会阻止构建。
CMake 可用 `-DH7_PYTHON_EXECUTABLE=/path/to/python` 指定装有 PyYAML 的 Python 3.9+ 解释器。
工具测试命令为 `python3 -m unittest discover -s Tools/Tests -p "test_*.py" -v`。

## 3. Control_Task 生命周期

需要自己维护控制循环时，可按清单[切换手写控制任务](../../docs/QYG_GUIDE.md#切换手写控制任务)。手写源码负责下述初始化、故障处理与调度，清单仍决定可编译的应用和硬件资源。

默认情况下，`Control_Task` 由 QYG 按当前模块清单生成到 `generated/control_task_generated.cpp`，并由 1 ms 线程标志唤醒。仅包含已启用模块的头文件、初始化和周期调用，典型顺序为：

```text
BoardTransport_Init(启用时) → RobotCmd_Init(启用时) → RemoteInput_Init / VisionInput_Init → Gimbal_Init / Chassis_Init / Shoot_Init(各自启用时)
BoardTransport_Poll(启用时) → RemoteInput_Update → KeyboardInput_Update(启用时) → VisionInput_Update → RobotCmd_Update → Gimbal_Update / Chassis_Update / Shoot_Update → ClientUI_Capture(启用时)
```

RobotCmd 初始化失败时控制任务停在延时循环；不会继续初始化电机应用。RobotCmd 在
消费者之前发布命令；反馈 getter 在调用时直接读取各 Application 的 Topic。
Gimbal/Chassis 板间轮询复用该任务，不创建额外控制任务。

## 4. RobotCmd：命令唯一入口

接口契约、发布时序与逐函数代码见 [RobotCmd 开发指南](RobotCmd/README.md)。

RobotCmd 不直接访问电机、CAN 或 IMU。输入链现在是：

```text
UART5 S.BUS → RemoteInput_Update → InputState(Remote)
USART1 VTM 0x0304 → KeyboardInput_Update → InputState(Keyboard，仅云台板可选)
InputState → SourceArbitration_Resolve → RobotCmd_Update → Output
```

`InputState` 是固定的四份状态，不是动态 Topic 路由。Remote 为安全许可：最近 50 ms
内必须有健康帧且通过 200 ms 解锁去抖。默认选择 Remote；只有遥控模式切换逻辑显式
调用 `InputState_Select()` 后，才选择 VTM 或 Keyboard。新来源必须在切换后提供新鲜
命令（100 ms 门限），否则进入安全态，不自动回退。Vision 只有在显式允许、目标新鲜
且当前来源允许云台控制时，才覆盖云台角目标；目标失效后云台进入 `LOCK`。
云台板的 [图传键鼠](Input/README.md#图传键鼠) 默认关闭，启用后由 CH5 选源。独立 Vtm 来源和 Vision 仍未绑定。

以下设置接口保留供已有调用方使用；控制任务运行时，仲裁结果在每次
`RobotCmd_Update()` 中覆盖缓存目标：

```cpp
void RobotCmd_SetGimbal(const GimbalCmd &command);
void RobotCmd_SetChassis(const ChassisCmd &command);
void RobotCmd_SetShoot(const ShootCmd &command);
bool RobotCmd_PushShootEvent(const ShootEvent &event);
```

连续命令写入本地缓存并设置 dirty 标志，`RobotCmd_Update()` 才通过已注入的 Output
发布；底盘命令每 10 ms 刷新。Setter 当前没有并发保护，应由 ControlTask 上下文调用，
不能直接从 ISR/UART 回调并发修改。S.BUS 驱动只在 UART 中断保存完整帧，
RemoteInput 和 KeyboardInput 都在 ControlTask 中读取设备数据并提交输入状态。

S.BUS 使用 UART5：帧新鲜度 50 ms，已解锁后[短暂丢帧可容忍](Input/README.md#帧健康与解锁)，failsafe 立即锁定；连续 200 ms 健康且
CH1–CH4 回中后解锁。CH2/CH1 映射底盘前后/左右，CH7 为速度档，CH10 负半轴为手动旋转；
CH5 跟随、CH3/CH4 云台与 CH6 发射暂未接入。旧步兵的 30/50 非 SI 参数不移植，
目前调试上限为 0.5 m/s 和 1 rad/s，实车使用前须确认方向、机械零位与限幅。
项目可在清单中[替换输入策略](Input/README.md#项目输入策略)。默认策略在 `peripherals.remote.protocol: wfly` 时 使用左摇杆平移、上左旋钮调平移比例、下左旋钮双向旋转，
解锁额外要求 CH15 回中，遥控档云台和发射仍禁用。完整映射见 [Input 指南](Input/README.md#可选-wfly-底盘映射)。
失联时清除未执行的发射事件，并立即发布 Gimbal `DISABLED`、Chassis `ZERO_FORCE`、Shoot `OFF`。
失去输入许可、获许可时切换来源或单独撤销发射许可时，均调用 `RobotCmd_DiscardShootEvents()`。
清理仍发生在新来源目标装载之前，命令发布频率与来源仲裁顺序不变。

RobotCmd 独立初始化时的默认值如下；ControlTask 随后初始化 UART5 输入互锁，
在 S.BUS 解锁前把云台覆盖为 `DISABLED`：

- Gimbal 为 `LOCK`，避免第一帧目标到达前跳向零点。
- Chassis 为 `ZERO_FORCE`。
- Shoot 总开关、摩擦轮和拨弹盘均关闭。

三个反馈 getter 都要求对应 Application 最近 100 ms 内发布；未发布或超时均返回
false，并保持调用者输出不变。RobotCmd 不再维护应用反馈的二次缓存。

## 5. Gimbal

### 5.1 数据输入

- `INS_State_Topic`：Yaw/Pitch/Roll 和机体系角速度。
- `Gimbal_Command_Topic`：目标角、前馈角速度和模式。

### 5.2 模式

| 模式 | 行为 |
| --- | --- |
| `DISABLED` | 关闭 Yaw/Pitch 输出 |
| `IMU` | 使用命令目标与 INS 状态执行闭环 |
| `LOCK` | 捕获并保持当前姿态，忽略命令目标字段 |

Yaw 使用 INS 角度/速度串级闭环，通过纯转矩指令输出 N·m；Pitch 将 INS
姿态误差转换为 MIT 电机位置/速度目标，并限制机械范围。两轴分别从清单取得驱动与接线。

初始化校验机构和控制参数，注册驱动。灵足驱动异步准备 MOTION 模式。Gimbal 不维护
就绪超时、退避、稳定窗口或 CAN 软件槽失败状态；各驱动通过 100 Hz 服务处理协议状态和掉线保护。已进入 FDCAN 硬件 FIFO 的帧由硬件自动重发。恢复后重置控制器
并捕获当前姿态，IMU 模式等待新目标，避免旧目标重放；DISABLED、INS 无效或初始化失败时请求功能失能。活动模式直接更新目标并计算控制，电机故障与未就绪输出由驱动保护；ready 只用于姿态捕获与恢复，不再通过 PrepareControl 作设备停机准入。

`UpdateTarget()` 将未就绪、首次就绪／恢复、进入 LOCK 合并为一次 `CapturePose()`。
未就绪期间每周期捕获，恢复当周期再次捕获并消费当前命令序号；其余周期才接收 IMU 新序号目标。
因此合并条件不改变控制器重置次数，也不允许恢复前的目标重放。

配置集中在 [Config/robot_params.yaml](../../Config/robot_params.yaml)（构建期生成 `gimbal_config_values.hpp`）。默认关闭云台编译选项；Yaw 转矩环
增益全零，Pitch 增益和限位来自参考机构示例，均须实机标定。完整公式、参数来源、
状态语义和测试见 [双轴云台说明](Gimbal/README.md)。

### 5.3 反馈

控制每 1 ms 更新，`GimbalFeedback` 每 10 个周期发布一次，包含姿态、角速度、INS
有效性和两轴电机的 `ready` 汇总；`Gimbal_GetStatus()` 根据当前事实提供诊断状态。

## 6. Chassis

底盘移植、框架接口及按函数代码例程见 [四舵轮底盘指南](Chassis/README.md)。
可选的力矩功率限幅与在线辨识见 [PowerControl](PowerControl/README.md)，已编入工程但尚未接入底盘控制链。

当前四舵轮底盘默认用 M3508 行走、GM6020 电流模式 1:1 直驱转向。行走轮可逐轮改用 M2006，减速比和速度环参数按型号区分。[Chassis.cpp](Chassis/Chassis.cpp) 负责控制逻辑与 DJI 电机管理，[SwerveKinematics.cpp](Chassis/SwerveKinematics.cpp) 负责四舵轮解算。

1. 对平移目标做向量模长限幅与 X/Y 独立加减速斜坡（换向先减至零），旋转速度独立限幅。
2. 无主动旋转且平移收杆时保持上一周期舵角，沿锁定轮向投影减速；运动时按 `(LF, RF, LB, RB)` 轮序分解四轮速度向量。
3. 由 `atan2` 与单圈绝对零位偏置 `steer_offset_rad` 计算舵角误差，超过 `±π/2` 时翻转轮速并走最短转向路径。
4. 轮速目标施加 `cos³(error)` 补偿（非 `ROTATE` 模式在死区内免衰减）与四轮同比限速，单轮换向时先零速闭环制动再斜坡反向起步。
5. 行走轮走速度环（协议电流原始值），舵向电机走角度/速度串级环（角度环输出 `rad/s`，速度环输出 GM6020 电流原始值）。

GM6020 驱动累计角从首帧单圈绝对编码器值起步，初始化校验 `steer_gear_ratio == 1.0`；标定须先确认 `wheel_reverse`/`steer_reverse`，再测各轮朝向车体 `+X` 时的舵向单圈角度填入 YAML 的 `steer_offset_deg`（度）。`Config/robot_params.yaml` 中 `chassis.calibration_confirmed` 默认 `false`，确认接线、方向、零位与 PID 参数前不会输出非零指令。
`NO_FOLLOW`、`FOLLOW_GIMBAL_YAW`、`ROTATE` 枚举保持框架契约，当前示范未接入云台相对角通道，三个活跃模式均按车体坐标速度执行；`ZERO_FORCE` 关闭两组输出。

反馈按非正方形通用的四轮运动学反解估算 `vx/vy/wz`，离线时清零速度，在线时经 1 kHz 一阶平滑后每 10 ms 发布。`online` 仅在八台电机均在线时为 true；`enabled` 表示已确认标定、命令新鲜且非 `ZERO_FORCE`、八台电机均 ready 且本周期两组输出提交成功。
任一电机离线、命令过期或组输出提交失败时，底盘立即对两个发送组请求失能并复位控制器状态；恢复、首次就绪或模式切换的首周期仅捕获当前舵角、行走目标清零，下一周期再响应运动目标。具体安全及调度边界见 [Chassis 安全说明](Chassis/README.md#安全掉线与反馈的实际边界)。

## 7. Shoot

接口、移植位置和按函数代码例程见 [Shoot 开发指南](Shoot/README.md)。

接口、移植位置和按函数代码例程见 [Shoot 开发指南](Shoot/README.md)。

发射控制分为连续状态和离散事件。

### 7.1 ShootCmd

- `ShootMode`：发射机构总开关。
- `FrictionMode` 与 `friction_speed_rad_s`：摩擦轮持续状态。
- `LoaderMode::STOP/REVERSE/BURST`：拨弹盘持续模式。
- `loader_speed_rad_s` / `shoot_rate_hz`：持续目标。

摩擦轮 M3508/C620 使用直连转子、无原厂减速箱，明确配置 `gear_ratio = 1.0`，
默认目标为 `25 rad/s`。型号仍决定 CAN 协议、ID、电流指令范围及温度反馈。
单弹 36°、反转 -360 deg/s 作为机械标定输入后分别
转换为约 0.62832 rad、-6.28319 rad/s。发射反馈字段均为输出轴 rad/rad/s。
拨弹角度环输出为速度目标，原 360 deg/s 限幅已换算为 `2π rad/s`。
摩擦轮和拨弹速度环增益尚无可靠实车整定记录，必须重新实车整定。

### 7.2 ShootEvent

`ShootOnce` 和 `ShootTriple` 必须通过 `RobotCmd_PushShootEvent()` 进入容量 8 的 FIFO。
相同事件连续 Push 两次代表两个动作，不得改成 Latest-Value 状态。

STOP 模式每周期最多消费一个事件：首次事件从当前反馈角建立目标，后续排队事件在已有
目标上累加 1 或 3 个弹位。拨弹盘未 ready 和恢复首周期会清队列并取消旧角目标，
恢复后的新事件从当前反馈角起步，具体边界见 [Shoot 开发指南](Shoot/README.md)。
BURST/REVERSE 取消事件角度保持；OFF 禁用输出并排空当前
队列，避免重新使能后补射。`ShootFeedback.enabled` 要求总开关为 ON、两组均 ready 且本周期提交成功。
每次成功 Push 只代表一个逻辑动作请求；事件按目标角累加，不等待前一发物理完成。
策略按模式提交拨弹速度或累计角度，驱动选择对应外环。总开关 OFF 时只请求失能。
任一组使能或目标提交失败时，取消旧动作并请求两组失能。详见 [Shoot 反馈边界](Shoot/README.md#控制周期与反馈边界)。
当前没有摩擦轮就绪、卡弹检测/回退、热量限制、裁判系统互锁或完整 FEEDING 状态机。

调用者必须检查 `RobotCmd_PushShootEvent()` 返回值。返回 false 表示 Shoot 未编入、输入未获许可或队列已满，本次动作
没有被接受。

## 8. Message Center 使用规则

| 数据 | 通道 | 示例 |
| --- | --- | --- |
| 最新状态 | `Topic<T>` | INS、GimbalFeedback |
| 连续目标 | `Topic<T>` | ChassisCmd、ShootCmd |
| 不可覆盖事件 | `EventQueue<T,N>` | ShootOnce、ShootTriple |
| Application 控制所属 Device | 直接调用 | 电机组 `Control()` |
| 在线状态 | Daemon | 电机反馈 Feed / StatusTask CheckAll |

完整接口、并发和通道所有权见 [Message Center 文档](../System/MessageCenter/README.md)。

ClientUI 的接口、数据来源、身份配置与客户端避让限制见 [HUD 示例](ClientUI/README.md)。
ControlTask 在机构更新后每 10 ms 采集显示快照，StatusTask 在设备服务后刷新，
不新增任务、不发布控制命令。在模块清单中添加 `ClientUI` 即可启用，默认关闭。

## 9. 添加新的 Application

1. 按机械功能建立目录和公开头文件，明确它拥有的 Device。
2. 定义初始化函数和单周期 Update；构造函数中不访问硬件。
3. 确定输入输出语义，并在 Message Center 中声明唯一静态通道。
4. 连续命令由唯一所有者发布；离散动作明确容量、溢出和禁用策略。
5. 在 `Control_Task` 中按数据依赖安排调用顺序，不轻易新增任务。
6. 用 CMake 选项控制尚未标定的硬件路径，默认状态必须安全。
7. 更新本文、Message Center 通道表、根 README 和架构图。

机械参数放 Application 的 Config，运行状态和设备实例放私有 Context；公共接口放 `.hpp`，
控制细节和私有 helper 留在 `.cpp`。Task 只安排初始化顺序和周期调用。

推荐接口形态：

```cpp
bool Example_Init(void);
void Example_Update(void);
```

若初始化失败，调用方必须能够继续初始化其他应用；Update 必须在设备未就绪时安全返回。

## 10. 实时性与错误处理

- Control_Task 使用 High1 优先级，BMI088 解算使用 High2；不要在控制周期等待 I/O。
- 反馈降频只减少跨模块复制，不改变设备控制频率。
- 电机/CAN 提交返回 false 时保留失败状态或执行明确重试策略。
- 不在控制循环动态分配内存、创建容器或进行无界遍历。
- 不在 Application 直接操作 DMA 缓冲或依赖回调参数超出其有效期。
- 所有角度、速度、时间和控制量必须注明单位。

## 11. 启用前检查

### Gimbal

- FDCAN 总线、节点 ID、机械范围和方向。
- 两轴驱动模式、协议量程与限值、Yaw 转矩 PID、Pitch MIT 增益及限位。
- INS 坐标系、角度符号和零位。

### Chassis

- 八个电机的总线、ID、方向和在线状态。
- 轮径、半长、半宽和四个舵向零位。
- 零速保持、最大速度和实际运动方向。

### Shoot

- 摩擦轮方向、目标速度和拨弹盘减速比。
- 单弹角度、三连发累加方向和角度环限幅。
- OFF、BURST、REVERSE 与排队事件的实机安全行为。

## 12. 开源适配

Application 边界、四舵轮运动学和基础发射控制参考 Meta-Embedded-NG，并适配为本工程
的 C++ Device、CMSIS-RTOS v2、静态 Message Center 和 CAN 提交语义。

## 13. 相关文档

- [框架总览](../../README.md)
- [BSP](../Middleware/BSP/README.md)
- [Message Center](../System/MessageCenter/README.md)
- [交互式架构图](../../Assets/Architecture/H7_BSP.html)
