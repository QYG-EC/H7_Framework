# QYG 使用手册

**只想改已有参数？** 先用 `qyg status` 确认目标模块已编入固件，再改 [robot_params.yaml](../Config/robot_params.yaml)，运行 `qyg check`，重新构建并烧录。日常调值不用执行 `sync`。

**想自由组合工程配置？** 通过 `Config/modules/*.yaml` 按「**外设 `peripherals` → 电机 `motors` → 应用 `apps`**」三层配置固件，再用 `qyg select` 切换清单并构建 `Debug` / `Release`。

## 命令速查

| 什么时候用 | 命令 | 会改什么 |
| --- | --- | --- |
| 新电脑装好开发环境 | `qyg doctor` | 只读检查工具链 |
| 查看当前清单的外设、电机、应用与自动依赖 | `qyg list [--manifest <名称>]` | 只读 |
| 复制默认输入策略 | `qyg new policy Driver` | 创建项目策略源码，不改清单 |
| 复制当前控制任务 | `qyg new control [-m 清单名]` | 生成可编辑的源码副本，保留原调度模式 |
| 创建自定义应用模板 | `qyg new app <名称>` | 新建 `User_File/Application/Custom/<名称>/`，同步清单 Schema，不自动启用 |
| 新建自定义模块清单（可选独立参数文件） | `qyg new manifest <名称> [--from <模板>] [--params <路径>] [--select]` | 新建 `Config/modules/<名称>.yaml` |
| 切换当前模块清单 | `qyg select [名称]` | 更新本地 `Config/.qyg_active`（不入库） |
| 对比两份清单或两份参数 YAML | `qyg diff <A> <B>` | 只读 |
| 在清单中增删应用或独立预编译驱动 | `qyg add/remove <名称>... [--manifest <名称>]` | 更新对应 `Config/modules/<名称>.yaml` |
| 确认清单、构建目录、应用开关和生成状态 | `qyg status [--build <目录>]` | 只读 |
| 校验参数、Schema 与当前模块清单 | `qyg check` | 只读检查 |
| 在配置头中新增字段或更新 Schema | `qyg sync` | 补齐参数 YAML，更新参数与模块清单编辑器 Schema |
| CubeMX 重新生成或硬件绑定变化后 | `qyg board check` | 只读检查 DMA、NVIC 中断优先级、FDCAN RAM 和清单绑定 |
| 查看串口、DMA 和中断拓扑 | `qyg bsp inspect [--manifest 名称] [--json]` | 默认使用当前清单，指定清单不存在或无效时返回错误 |
| 单独查看参数生成结果 | `qyg gen build/qyg-preview` | 将 C++ 配置头写到指定目录，正常构建由 CMake 调用 |
| 单独查看模块代码生成结果 | `qyg gen-modules build/qyg-mod-preview` | 生成 CMake 片段、板级配置、电机绑定、任务与传输代码 |

## 第一次使用

在仓库根目录打开终端，激活 Python 3.9+ 虚拟环境，执行以下命令。

```sh
python -m pip install -e Tools/ConfigGen
qyg doctor
qyg list
qyg status
qyg check
qyg board check
```

安装会带上 PyYAML。命令会从当前目录向上查找所属项目。已安装 PyYAML 时也可以用 `python Tools/ConfigGen/qyg.py <子命令>` 代替 `qyg <子命令>`。

## 三层模块清单：外设 → 电机 → 应用

清单存放在 `Config/modules/<名称>.yaml`，编辑器补全与校验 Schema 由 `qyg sync` 维护在 `Config/modules/module_manifest.schema.json`。新建自定义清单时建议在首行保留 `# yaml-language-server: $schema=./module_manifest.schema.json`。仓库默认提供：

| 清单 | 说明 |
| --- | --- |
| `default` | 安全默认：关闭所有应用、通信外设与电机，仅保留基础板载供电与 ADC |
| `dual_gimbal` | 双板云台端：`Gimbal` + `Shoot` + 板间通信（发 `ChassisCmd` / 收 `ChassisFeedback`）+ 5 台电机 |
| `dual_chassis` | 双板底盘端：`Chassis` + 裁判系统 + 板间通信（发 `ChassisFeedback` / 收 `ChassisCmd`）+ 8 台底盘电机 |
| `single_board` | 单板全功能：`Gimbal` + `Chassis` + `Shoot` + `ClientUI` + 全部 13 台电机 |

切换清单并构建：

```sh
qyg select dual_gimbal
cmake --preset Debug
cmake --build --preset Debug
```

`SingleBoard`、`GimbalBoard`、`ChassisBoard` 预设已移除，只保留 `Debug` 和 `Release`。切换清单后直接执行 `cmake --build --preset Debug` 会自动触发重新配置，避免上一份清单的源码和宏残留。

配置时传入 `-DH7_MODULE_MANIFEST=<名称>` 会将清单固定在该构建目录的 CMake 缓存中。`qyg status --build build/Debug` 会显示覆盖值和 `qyg select` 的选择，并按实际生效的清单检查模块、参数和固件。执行 `cmake --preset Debug -DH7_MODULE_MANIFEST=` 可恢复跟随 `qyg select`。

用清单确定参数文件时，`qyg sync` 和 `qyg gen` 遇到缺失或无效的清单会报错退出，不会改写默认参数或生成头文件。`qyg diff` 也会报告清单错误。

### ① 外设层（`peripherals`）

未启用的外设不会编译对应驱动源码，也不会自动初始化：

- **板载外设**：`imu`（BMI088 + 姿态解算任务）、`flash`（W25Q64）、`adc`、`power`、`indicators`（WS2812/蜂鸣器/按键）、`usb_debug`（EricTool + USB 调试任务 `TransportTask`）。
  - `power_outputs` 可列出上电时启用的 `dc24_0`、`dc24_1`、`dc5`。例如 `power: true` 配合 `power_outputs: [dc5]` 仅开启 5 V。请在烧录前核对接线。
  - `indicator_devices` 可列出 `ws2812`、`buzzer`、`key`。灯和按键的周期回调随各自开关启用。蜂鸣器初始化保持静音。`ws2812_rgb: [0, 16, 0]` 设置灯的启动颜色，RGB 分量为 0～255 的整数，默认全零。
  - 以上字段与 `power`、`indicators` 同级。总开关关闭时保留子项选择但不启用。为兼容旧清单，省略列表表示该组全部选中，显式写 `[]` 表示全部取消。修改后需重新构建并烧录。
  - 五组可选的详细设置与各自的布尔开关同级。可只写需要覆盖的字段，关闭外设不会丢失参数。VS Code 中点击卡片展开设置，右上角开关负责启停。下例展示默认值。

    ```yaml
    peripherals:
      indicators_config: {led_period_ms: 10, buzzer_hz: 4000, key_period_ms: 50}
      imu_config:
        tau_accel_s: 3.0
        rest_min_s: 1.5
        rest_filter_s: 0.5
        rest_gyro_deg_s: 3.5
        rest_accel_m_s2: 0.5
        bias_clip_deg_s: 2.0
        motion_bias: true
        rest_bias: true
      usb_debug_config: {frequency_hz: 1000, channels: [yaw, pitch, roll]}
      flash_config: {mode: normal, timeout_ms: 5000}
      adc_config: {vref_v: 3.3, divider_ratio: 11.0, period_ms: 10}
    ```

    - 灯刷新周期为 1～1000 ms，仅在颜色变化时发送。蜂鸣器初始频率为 20～20000 Hz，上电响度始终为零。按键 GPIO 采样周期为 1～100 ms，边沿状态仍由 1 ms 回调处理。灯和按键需同时开启总开关与子项。开机音乐可独立启用蜂鸣器。
    - IMU 的 VQF 加速度滤波时间常数和静止判定时间均为 0.1～30 s。可设置静止检测滤波时间、角速度和加速度残差阈值及零偏限幅。运动与静止零偏估计独立开关，不更改传感器采样率。
    - USB 频率取 1000 的正整数约数，实际发送受任务调度和 USB 忙状态影响。按列表顺序发送至少一个不重复的通道。可选姿态角 `yaw/pitch/roll` (rad)、校正角速度 `gyro_x/y/z` (rad/s)、原始加速度 `accel_x/y/z` (m/s²)、温度 `temperature` (°C)、四元数 `quat_w/x/y/z`、零偏 `bias_x/y/z` (rad/s)、加速度模长 `accel_norm` (m/s²) 和解算周期 `dt` (s)。需启用 IMU 才有更新。
    - Flash 选择 `normal` 或只读 `memory_mapped`。普通模式自动轮询超时为 1～60000 ms，独立于擦除超时和同步接口的等待上限。映射模式要求芯片支持并已启用四线读取。
    - ADC1 通过 1 ms 任务每 1～50 ms 采样一次。电源模块启用时，电压按 16 位采样值 ÷ 65536 × 参考电压 × 分压系数换算。换算值参与 IMU 加热保护，需按电路核对。超过 100 ms 的数据仍按无效处理。引脚、时钟和 DMA 由 CubeMX 管理。
- **USB 协议栈与逻辑端口**：`usb` 可选，用于在 `none`（不编译 USB 栈）、`st_usb`（ST 单路 CDC）和 `cherryusb`（1～4 路 CDC-ACM 复合设备）间切换；省略或 `null` 时按 `usb_debug` 自动兼容 `st_usb` / `none`。
  - 每个逻辑端口指定 `id`（生成 `USB_PORT_<ID>` 枚举和 `99-h7-usb.rules` 的 `SYMLINK+="h7_<id>"`）、`role`（`erictool` 波形遥测、`raw_cdc` 业务自定义协议、`uart_bridge` USB↔UART 透传桥接）及可选 `label`。
  - `role: uart_bridge` 须填写 `uart`，与 `remote`/`referee`/`vtm` 共用串口冲突检测并要求该串口同时配置 RX 与 TX DMA。
  - QYG 自动为 `cherryusb` 分配接口号、IN/OUT 端点和 STM32H723 DWC2 专用 FIFO（上限 8 IN EP / 8 OUT EP / 1024 words），并生成 `usb_generated.h/.cpp` 与 `99-h7-usb.rules`，无需手工修改 CubeMX 生成文件。
- **串口选择**：`qyg bsp inspect --json` 的每个串口通过 `role_errors` 列出不满足的设备要求。遥控器需要指定接收帧格式，裁判和 USB 串口桥需要收发 DMA，图传需要接收 DMA。裁判和老图传要求 115200 8N1，新图传要求 921600 8N1。先在 CubeMX 配好串口并生成代码，固件仅检查参数。每个串口只能绑定一个角色。
- **遥控器**：`remote: { uart: UART5, protocol: sbus | wfly }`（`null` 表示不启用）。
- **裁判与图传**：`referee: { uart: USART1 }`、`vtm: { uart: USART1, type: legacy | new }`；`referee_protocol` 可选 `2026`（默认）或 `2027`。`legacy` 为老图传（115200 bps，仅解析 `0xA5` 帧，**仅支持 RM2027 之前协议**）；`new` 为新图传（921600 bps，支持 `0xA9 0x53` 遥控帧与 `0xA5` 帧，RM2026/2027 均可用，见[裁判系统协议模块](../User_File/Device/Peripheral/Referee/README.md)）。
- **超级电容（独立模块）**：`supercap: { bus: FDCAN1 }`（`null` 表示不编译 [super_cap.cpp](../User_File/Device/Peripheral/SuperCap/super_cap.cpp)）。启用后 QYG 在自动生成的 `Control_Task` 启动阶段自动调用 `SuperCap_Init(BoardConfig_Get().supercap_bus)` 并纳入同总线 CAN ID（`0x061`/`0x051`）冲突检查，应用层直接调用 `SuperCap_Poll()` 与 `SuperCap_GetSnapshot()`。
- **板间通信**：`board_transport: { bus: FDCAN2, send: [...], receive: [...] }`（`null` 表示不启用）。可使用原有 `ChassisCmd` 与 `ChassisFeedback`，或选用[哨兵 A2 协议](../User_File/System/Transport/README.md#哨兵-a2)。两种协议不能混用。
- **硬件检查**可用 `./qyg board check --active` 检查当前清单，或用 `-m 名称` 指定清单。构建只检查构建清单的绑定，`./qyg board check` 仍检查所有清单。公共检查包含 CubeMX 串口参数与生成代码的一致性、TIM4 控制调度 1 kHz、TIM5 计数 1 MHz 与 3600 s 溢出以及两路更新中断。
- **板载信号**由 CubeMX 的 GPIO Label 与 Signal 确定。BMI088 使用 `BMI088_RX__SPI_MOSI`、`BMI088_TX__SPI_MISO`、`BMI088_CLK__SPI_CLK` 和 `HEATER__PWM`，WS2812 使用 `WS2812_RX__SPI_MOSI`。蜂鸣器使用 `BUZZER__PWM` 并要求计数频率 1 MHz。未标注时兼容原 MC-02 的 PB15。迁移时检查实际接线、SPI 时序、PWM 量程和 DMA 可达性。`./qyg bsp inspect --json` 的 `onboard` 显示绑定。
- **中断与 USB**沿用 CubeMX。EXTI 优先级由生成代码设置，CherryUSB 使用 IOC 的 OTG_HS 优先级及 48 MHz USB 时钟源，仅 HSI48 启用 SOF 校准。
- **CAN 帧格式**由 CubeMX 管理。QYG 读取 `H7_BSP.ioc` 并核对 `Core/Src/fdcan.c`，不覆盖控制器配置。旧清单请移除 `peripherals.can_fd`。要收发 FD 板间消息，请先在 CubeMX 为对应总线启用 FD 并生成代码，再设置 `peripherals.board_transport.fd: true`，见[配置示例](../User_File/System/Transport/README.md)。
- **CAN 扩展帧**：`can_extended` 可选；当某条 FDCAN 上声明了 `VESCMotor` 或 `RobStrideMotor` 时，QYG 会自动开启该总线扩展帧。

### ② 电机层（`motors` 与 `motor_drivers`）

在 `motors` 中直接按名称声明整车挂载的电机，包括驱动、所在 FDCAN 总线、节点 ID 及协议参数：

```yaml
motors:
  gimbal_yaw:
    driver: DMMotor
    bus: FDCAN1
    id: 0x03
    feedback_id: 0x005
    mode: MIT
  arm_joint:
    driver: LKMotor
    bus: FDCAN2
    id: 1
```

- **自动驱动裁剪**：`motors` 中使用到的电机驱动会自动引入编译并注册到 `StatusTask::ServiceAll()`；如需在不声明具体电机时预编译某驱动用于手动上电调试，可额外写入 `motor_drivers: [DMMotor, ...]`（或执行 `qyg add <驱动名>`）。
- **强类型硬件绑定**：QYG 生成 `board_motors_generated.hpp`（通过 [board_motors.h](../User_Config/Board/board_motors.h) 引入），为每台电机生成 `BoardMotors::<名称>()` 接线描述（含 `bus`、`id`、`feedback_id`、型号与模式），开发者编写自定义 App 时可直接读取，无需改动 `BoardConfig`。
- **同总线 CAN ID 冲突检查**：编译前统一检查同一条 FDCAN 上所有电机（达妙收发 ID、大疆 RX ID 及共享发送帧槽位、瓴控单机/广播 ID、VESC/RobStride 节点 ID）、`supercap`（`0x051`/`0x061`）和 所选 `board_transport` 消息 ID 是否冲突。

#### 底盘行走轮换型

默认行走轮为 M3508。要将左前轮改为 M2006，在当前清单中将 `chassis_wheel_fl` 绑定的电机型号改为 `M2006`，保留 DJI 电流模式。核对四轮同总线、同帧组与槽位唯一性。变更前将 `chassis.calibration_confirmed` 保持为 `false`，在参数文件填写实际的 `m2006_gear_ratio` 与 `m2006_speed_pid`。同一型号共用一套参数。参见[分型号参数及接口](../User_File/Application/Chassis/README.md#机构参数与控制链)。

#### 电机角色与能力

内置云台、底盘和发射应用通过 `AppMotors::<角色>()` 读取接线。清单省略 `motor_bindings` 时使用同名电机。例如把云台的物理实例 `gimbal_yaw` 改名为 `head_axis`，保留原有接线，在清单顶层增加以下映射即可。

```yaml
motor_bindings:
  gimbal_yaw: head_axis
```

映射在当前清单内共享，右侧直接引用 `motors` 的物理名称。QYG 按实际电机检查驱动、型号、模式、独占关系与 DJI 帧分组。`qyg list` 显示映射，`qyg diff` 可比较两份清单的绑定。切换前核对方向、减速比、限位与标定。

自定义应用在 `module.yaml` 中声明角色。下面的应用要求电机支持 MIT 五参数控制。

```yaml
requires:
  motors: [joint]
  motor_constraints:
    joint: {capabilities: [mit]}
```

`mit` 接受 MIT 模式的 DMMotor 和支持 MOTION 的 RobStrideMotor。应用可用 `MitAxis<AppMotorDrivers::joint>` 按绑定实例化驱动，见[云台接入](../User_File/Application/Gimbal/README.md#参数配置)。旧应用直接调用 `BoardMotors::joint()` 会固定访问同名物理实例，使用角色映射前先改为 `AppMotors::joint()`。

### ③ 应用层（`apps`）

内置 `Gimbal` 的两轴可分别选用达妙 MIT 或灵足 MOTION。灵足参数在对应轴的 `rs_*` 字段填写，默认零值会阻止检查和生成通过。`Shoot` 的摩擦轮与拨弹盘各自独占 DJI 发送帧，
同一总线上要分属不同帧组，例如摩擦轮用 2、3 号，拨弹盘用 8 号。
在 `shoot` 参数中分别核对左右摩擦轮与拨弹盘方向。拨弹减速比 `loader_gear_ratio` 为 0 时使用电机型号默认值。
更换机构时参见 [Shoot 驱动接口与标定参数](../User_File/Application/Shoot/README.md#参数单位与设备绑定)。

从旧清单迁移时，将 `modules` 中的应用放入 `apps`，把 `BoardTransport` 和原 `transport`
合为 `peripherals.board_transport`。原 `hardware` 的外设绑定移到 `peripherals`，
电机总线与原参数文件的电机 ID、反馈 ID 合并到 `motors`。自定义参数文件也需要移除这些旧字段。
可对照 [dual_gimbal.yaml](../Config/modules/dual_gimbal.yaml) 和 [dual_chassis.yaml](../Config/modules/dual_chassis.yaml)。

- **内置示例应用**：`Gimbal`、`Chassis`、`Shoot`、`ClientUI`、`KeyboardInput`、`RobotCmd`、`BuzzerMusic`、[`Diagnostics`](../User_File/System/Transport/README.md#诊断模块)、[`BlackBox`](../User_File/Application/BlackBox/README.md)，均可选启用。自定义应用也可以用同一份清单启停。
- 物理接线（总线与 ID）归属 `Config/modules/*.yaml`，纯算法与机构调参（PID、减速比、限位、零位）归属 [robot_params.yaml](../Config/robot_params.yaml)。
- 未选择任何 `Shoot.v1` 实现时，控制策略、两组驱动实现、`Shoot_Init()`、`Shoot_Update()` 会同时退出构建，`RobotCmd_Init(..., false)` 禁止射击事件。

例如复制一份清单并移除发射功能：

```sh
qyg new manifest my_gimbal --from dual_gimbal --params Config/params/my_gimbal.yaml --select
qyg sync                      # 首次创建独立的 Config/params/my_gimbal.yaml
qyg remove Shoot
qyg diff dual_gimbal my_gimbal
qyg list
cmake --build --preset Debug
```

`params` 字段可选，省略或设为 `null` 时默认沿用 [robot_params.yaml](../Config/robot_params.yaml)。仓库已提供 [.github/workflows/ci.yml](../.github/workflows/ci.yml)，自动执行 `qyg check`、`qyg board check`、`unittest`、`qyg sync` 幂等检查以及全部 4 份内置清单的 `Debug` 固件构建。

#### 接入自定义应用

以新增 `Arm` 为例，在仓库根目录执行以下命令。已有代码时跳过第一步，按 [Application 接入约定](../User_File/Application/README.md#自定义应用) 补上 `module.yaml`。

```sh
qyg new app Arm
qyg add Arm
qyg check
qyg list
cmake --build --preset Debug
```

模板包含空的初始化和周期函数以及参数头文件，不操作硬件。新建时自动同步清单 Schema。手动迁入已有应用后运行 `qyg sync`。
`qyg list` 的 `Built-in apps` 和 `Custom apps` 分别列出框架内置应用和已发现的自定义应用，`Apps` 列出清单显式启用的应用。
先在板级清单中配好模块声明的外设与电机，缺少依赖或重复占用电机时，添加操作会报错并保留原清单。
若构建目录固定了清单，请用 `qyg status --build build/Debug` 核对，并给上面的清单命令加 `-m <名称>`。

在 `Arm_Config.hpp` 的结构体中添加带默认值的字段，在插件中点「同步参数」或运行 `qyg sync`，即可通过「调节参数」编辑。详见[自定义应用参数](../User_File/Application/README.md#自定义应用参数)。

使用自动调度时，修改已启用的 `module.yaml` 后直接重新构建即可。执行 `qyg remove Arm` 再构建会移除该应用的源码与调度，保留目录和硬件配置。
彻底删除模块时先从所有相关清单移除，清理手写任务中的调用，备份并移除参数文件中对应的 `custom_arm` 节，再删除应用目录并运行 `qyg sync`。

#### 复制内置应用为项目实现

在「模块管理」打开 Gimbal、Chassis 或 Shoot，点「复制为自定义实现」。确认后立即在
`User_File/Application/Custom/<名称>/` 创建独立源码、头文件和模块描述，并复制已保存的参数、更新两份 Schema。
当清单已启用原实现时，工作台会把替换加入草稿。核对设备、方向和参数后再保存。
撤销草稿会保留新文件和参数。已有项目实现可直接从对应下拉框选择。

| 功能 | 实现选择 | 从已有代码起步的命令 |
| --- | --- | --- |
| 云台 | `Gimbal.v1` | `qyg new app MyHead --from Gimbal -m dual_gimbal` |
| 底盘 | `Chassis.v1` | `qyg new app MyBase --from Chassis -m dual_chassis` |
| 发射 | `Shoot.v1` | `qyg new app MyFeed --from Shoot -m dual_gimbal` |

命令行复制不修改板级清单。以底盘为例，复制后在工作台选择 `MyBase` 或将清单 `apps` 中的
`Chassis` 换成 `MyBase`，再运行 `qyg check -m dual_chassis`。切回时只换回应用名。
手写控制任务须同步修改头文件、初始化和更新调用。

- 副本保留电机角色与型号约束、所需外设和已有 DJI 发送组。底盘保留运动学和驱动源码，发射保留两组驱动源码。
- `custom_mybase` 初始值取自所选清单参数文件的 `chassis` 节。换型、重新标定时核对当前实现的参数节。
  多个参数文件的工程还须对其他清单运行 `qyg sync -m <名称>` 并核对新增参数。
- 使用空模板时，运行例如 `qyg new app MyBase --template Chassis.v1`。模板默认关闭，初始化返回 `false`。
  也可用 `Gimbal.v1` 或 `Shoot.v1`。已有代码可直接声明 `provides`，详见[应用替换与输入阶段](../User_File/Application/README.md#应用替换与输入阶段)。
- `qyg new app MyInput --template input` 创建仲裁前的输入适配。启用后用 `qyg list` 确认。

#### 切换输入策略

需要修改遥控通道、选源、视觉开关或机构许可时，在「模块管理 → RobotCmd → 输入策略」点击「复制默认策略」。
输入 `Driver` 后会立即创建源码，切换操作进入清单草稿。点「打开策略」编辑，保存清单并重新构建。
切回「默认映射」或撤销草稿会保留源码。

命令行使用 `qyg new policy Driver`，然后在使用 RobotCmd 的清单顶层加入以下字段。

```yaml
input_policy: User_File/Application/Input/Policy/Driver.cpp
```

移除字段即可恢复默认策略。每份清单只选择一个文件，路径须指向上述目录中的常规 `.cpp` 文件。
`qyg check` 检查路径，`qyg list` 显示选用的策略。未启用 RobotCmd 时不编入该文件。
策略与手写控制任务相互独立，接入规则见[项目输入策略](../User_File/Application/Input/README.md#项目输入策略)。

#### 切换手写控制任务

默认由 QYG 生成 `Control_Task`。需要自己控制初始化顺序和调度时，先保存当前清单。在插件「模块管理」中点「复制为手写任务」，检查生成的源码后保存清单草稿。也可以选择 `User_File/Task/Control/` 下已有的 `.cpp` 文件。

使用命令行时，以 `dual_chassis` 为例，执行 `qyg new control -m dual_chassis` 复制当前自动任务。命令只创建源码，不覆盖已有文件。然后在 `Config/modules/dual_chassis.yaml` 顶层添加以下配置。

```yaml
control:
  mode: custom
  source: User_File/Task/Control/dual_chassis.cpp
```

- 构建只编译选定的 `extern "C" void Control_Task(void *argument)` 实现。任务创建和 1 ms 唤醒仍由框架负责。源码必须直接位于上述目录，文件主名用字母或数字开头，可含下划线和短横线。
- 副本只反映创建时的清单。后续增删应用、修改 `period_ms` 或调整板间通信后，须自行维护调用、故障保护和调度。清单仍检查依赖和硬件绑定，`qyg check` 无法验证手写代码的执行顺序或实际输出。
- 切回「自动生成」或删除清单顶层 `control` 后重新构建即可恢复。手写源码保留。用 `qyg list` 核对任务来源。

#### 蜂鸣器开机音乐

`BuzzerMusic` 默认关闭。在插件「模块管理 → BuzzerMusic」中启用并保存，或运行 `./qyg add BuzzerMusic`。关闭时运行 `./qyg remove BuzzerMusic`。修改后重新构建固件。

- 模块自动引入蜂鸣器驱动和现有 1 ms 任务，独立于 `indicators` 和 `indicator_devices`。仅开启板载蜂鸣器时保持静音。
- 初始化完成后按哨兵工程的曲谱播放一次，响度为 1，曲终或满 10 秒即静音。系统初始化致命失败或蜂鸣器 PWM 启动失败时跳过播放。
- 通过「打开曲谱」编辑 [BuzzerScore.hpp](../User_File/Application/BuzzerMusic/BuzzerScore.hpp) 中的 `score`，每项依次是频率（Hz，0 为休止）、发声时长和间隔（均为 ms）。音高由曲谱决定。替换后重新构建。

## 场景一　改了云台参数，怎么确认会生效？

先执行 `qyg status --build build/Debug`。确认目标模块已在当前清单编入后，在 [robot_params.yaml](../Config/robot_params.yaml) 的现有 `gimbal` 节中修改参数（示例值不代表实车推荐值）：

```yaml
gimbal:
  yaw_angle_kp: 8.0
```

保存后执行：

```sh
qyg check
cmake --build --preset Debug
qyg status --build build/Debug
```

参数在编译时写入固件，修改本机 YAML 不会实时改变板上的参数。不要直接编辑 `generated/` 下的头文件。

## 场景二　新增一个可调参数

在对应配置头（例如 [Gimbal_Config.hpp](../User_File/Application/Gimbal/Gimbal_Config.hpp)）的配置结构体中加入带默认值的成员，随后执行：

```sh
qyg sync
git diff -- Config/robot_params.yaml Config/robot_params.schema.json
qyg check
```

已有 YAML 值不会被新的 C++ 默认值覆盖。字段类型、单位和各模块配置入口见 [Application 配置与调参](../User_File/Application/README.md#配置与调参)。

## 场景三　CubeMX 重新生成了代码

1. 执行 `git status --short`、`qyg bsp inspect` 和 `qyg board check`，检查默认任务、重复 USB 初始化、FDCAN 内存重叠、DMA 冲突和中断配置。SPI2 需要同时配置 RX 和 TX DMA，UART/SPI 的 RX 和 ADC 采样方向为外设到内存，TX 为内存到外设。必须开启控制任务使用的 `TIM4_IRQn`，受检中断的抢占优先级数值不得小于 FreeRTOS 的 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`（当前为 5）。
2. UART、SPI 的 DMA 使用字节宽度，ADC 使用半字宽度，内存地址递增、外设地址固定。板载 ADC1 要求循环 DMA。S.BUS 和 WFLY 需要 RX DMA、100000 波特率、含偶校验的 9 位字长及 2 个停止位。启用 IMU 或 Flash 的清单分别需要 `EXTI15_10_IRQn`、`OCTOSPI2_IRQn`。
3. 重新构建时，QYG 会自动按最新的 `H7_BSP.ioc` 生成 `bsp_generated.h/.cpp`（只为实际启用/配置了 DMA 的 UART/SPI/ADC/OSPI 分配 `.dma_buffer` 与路由表），无需手改 BSP 驱动中的外设列表。

更完整的步骤见 [CubeMX 协作指南](CUBEMX_WORKFLOW.md)。

## 常见提示怎么处理

| 提示或现象 | 处理方法 |
| --- | --- |
| 找不到 `qyg` | 确认终端已激活安装 QYG 的 Python 环境，或使用 `python Tools/ConfigGen/qyg.py` |
| CAN 接收/发送 ID 冲突或共享帧槽位冲突 | 检查同总线上的电机 ID、`supercap (0x051/0x061)` 与 所选 `board_transport` 的收发 ID |
| 串口冲突 / 重复发布者 / 未知消息 | 检查当前 `Config/modules/<名称>.yaml` 的 `peripherals` 配置 |
| 内置应用提示缺少电机声明或发送组不一致 | 在 `motors` 中补齐对应电机，或关闭该内置应用 |
| `chassis.calibration_confirmed` 为 `false` | 这是允许保留的安全默认状态，完成实车标定前请保留该值 |
| 存在多个构建目录 | 给 `qyg status` 加上 `--build` 指定目标目录 |
| 构建找不到 PyYAML | 核对 CMake 缓存中的 `H7_PYTHON_EXECUTABLE`，指向装有 PyYAML 的解释器 |

参数、清单与板级检查通过后，仍需在实机上验证接线、方向、限幅和控制效果。
