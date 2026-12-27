# QYG 使用手册

**只想改已有参数？** 先用 `qyg status` 确认目标模块已编入固件，再改 [robot_params.yaml](../Config/robot_params.yaml)，运行 `qyg check`，重新构建并烧录。日常调值不用执行 `sync`。

**想自由组合模块？** 通过 `Config/modules/*.yaml` 清单管理功能模块、电机驱动、硬件接线和可选 `BoardTransport`，再用 `qyg select` 切换清单并构建 `Debug` / `Release`。

## 命令速查

| 什么时候用 | 命令 | 会改什么 |
| --- | --- | --- |
| 新电脑装好开发环境 | `qyg doctor` | 只读检查工具链 |
| 查看当前清单、手选模块与自动依赖 | `qyg list [--manifest <名称>]` | 只读 |
| 新建自定义模块清单（可选独立参数文件） | `qyg new manifest <名称> [--from <模板>] [--params <路径>] [--select]` | 新建 `Config/modules/<名称>.yaml` |
| 切换当前模块清单 | `qyg select [名称]` | 更新本地 `Config/.qyg_active`（不入库） |
| 对比两份清单或两份参数 YAML | `qyg diff <A> <B>` | 只读 |
| 在清单中增删功能模块或电机驱动 | `qyg add/remove <名称>... [--manifest <名称>]` | 更新对应 `Config/modules/<名称>.yaml` |
| 确认清单、构建目录、应用开关和生成状态 | `qyg status [--build <目录>]` | 只读 |
| 校验参数、Schema 与当前模块清单 | `qyg check` | 只读检查 |
| 在配置头中新增字段或更新 Schema | `qyg sync` | 补齐参数 YAML，更新参数与模块清单编辑器 Schema |
| CubeMX 重新生成或硬件绑定变化后 | `qyg board check` | 只读检查硬件资源和清单绑定 |
| 单独查看参数生成结果 | `qyg gen build/qyg-preview` | 将 C++ 配置头写到指定目录，正常构建由 CMake 调用 |
| 单独查看模块代码生成结果 | `qyg gen-modules build/qyg-mod-preview` | 生成 CMake 片段、板级配置、任务与传输代码 |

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

## 模块清单与自由组合

清单存放在 `Config/modules/<名称>.yaml`，编辑器补全与校验 Schema 由 `qyg sync` 维护在 `Config/modules/module_manifest.schema.json`。新建自定义清单时建议在首行加上 `# yaml-language-server: $schema=./module_manifest.schema.json`（使用 `qyg add` / `qyg remove` 会自动保留文件头部注释和该声明）。仓库默认提供：

| 清单 | 说明 |
| --- | --- |
| `default` | 安全默认：关闭所有运动模块、电机驱动与板间通信 |
| `dual_gimbal` | 双板云台端：`Gimbal` + `Shoot` + `BoardTransport`（发 `ChassisCmd` / 收 `ChassisFeedback`）+ `DMMotor` + `DJIMotor` |
| `dual_chassis` | 双板底盘端：`Chassis` + `BoardTransport`（发 `ChassisFeedback` / 收 `ChassisCmd`）+ `DJIMotor`（无 `RobotCmd`） |
| `single_board` | 单板全功能：`Gimbal` + `Chassis` + `Shoot` + `ClientUI` + `DMMotor` + `DJIMotor` |

切换清单并构建：

```sh
qyg select dual_gimbal
cmake --preset Debug
cmake --build --preset Debug
```

`SingleBoard`、`GimbalBoard`、`ChassisBoard` 预设已移除，只保留 `Debug` 和 `Release`。切换清单后直接执行 `cmake --build --preset Debug` 会自动触发重新配置，避免上一份清单的源码和宏残留。

配置时传入 `-DH7_MODULE_MANIFEST=<名称>` 会将清单固定在该构建目录的 CMake 缓存中。`qyg status --build build/Debug` 会显示覆盖值和 `qyg select` 的选择，并按实际生效的清单检查模块、参数和固件。执行 `cmake --preset Debug -DH7_MODULE_MANIFEST=` 可恢复跟随 `qyg select`。

用清单确定参数文件时，`qyg sync` 和 `qyg gen` 遇到缺失或无效的清单会报错退出，不会改写默认参数或生成头文件。`qyg diff` 也会报告清单错误。

### 手动引入与自动依赖

- **手动功能模块**：`Gimbal`、`Chassis`、`Shoot`、`ClientUI`、`KeyboardInput`、`BoardTransport`、`RobotCmd`。
- **手动电机驱动**：`DMMotor`、`DJIMotor`、`LKMotor`、`VESCMotor`、`RobStrideMotor`。当前 `Gimbal` 需要手动引入 `DMMotor`，`Chassis` 与 `Shoot` 需要手动引入 `DJIMotor`；QYG 不会自动补加电机驱动。
- **自动依赖**：`IMU`、`InputCore`、`RemoteInput`、`VisionInput`、`PowerControl`、`Referee`、`VTM`、`TransportProtocol`、`UsbTelemetry`、`Tim1msTask`（以及按需自动引入的 `RobotCmd`）由 QYG 自动解析，可通过 `qyg list` 区分。

例如复制一份清单后移除发射功能：

```sh
qyg new manifest my_gimbal --from dual_gimbal --params Config/params/my_gimbal.yaml --select
qyg sync                      # 首次创建独立的 Config/params/my_gimbal.yaml
qyg remove Shoot
qyg diff dual_gimbal my_gimbal
qyg list
cmake --build --preset Debug
```

`params` 字段可选，省略或设为 `null` 时默认沿用 [robot_params.yaml](../Config/robot_params.yaml)。切换清单后 CMake 会同时切换源码、硬件绑定、板间传输和参数文件。仓库已提供 [.github/workflows/ci.yml](../.github/workflows/ci.yml)，自动执行 `qyg check`、`qyg board check`、`unittest`（含主机 C++ 传输测试）、`qyg sync` 幂等检查以及全部 4 份内置清单的 `Debug` 固件构建。

移除 `Shoot` 后，`Shoot.cpp`、`Shoot_Init()`、`Shoot_Update()` 会同时退出构建，`RobotCmd_Init(..., false)` 禁止射击事件。

### 硬件绑定与 BoardTransport

每份清单同时维护模块与硬件接线（CAN 总线、串口、`remote_protocol`、`can_extended` 与板载外设开关），以及可选的 `transport` 段（`bus`、`send`、`receive`）。

在 `hardware` 下设置 `referee_protocol: 2027`，重新构建后裁判系统与图传使用 RM2027 协议。
内置清单和省略此项的旧清单使用 2026。串口绑定和波特率见[裁判系统协议模块](../User_File/Device/Peripheral/Referee/README.md)。

- 首版支持消息：`ChassisCmd`（`0x141`）和 `ChassisFeedback`（`0x222`），可分别配置发送和接收。
- QYG 会阻止缺失功能依赖、缺少电机驱动、串口冲突、重复本地发布者、收发自环及未知传输消息；纯发送模式不注册接收回调，也不会把提交成功当作对端在线。
- 详见 [双板 Transport](../User_File/System/Transport/README.md)。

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

1. 执行 `git status --short` 和 `qyg board check`，检查是否出现默认任务、重复 USB 初始化、FDCAN 内存重叠、DMA 冲突或清单绑定冲突。
2. 修复问题后重新运行 `qyg board check` 并构建。

更完整的步骤见 [CubeMX 协作指南](CUBEMX_WORKFLOW.md)。

## 常见提示怎么处理

| 提示或现象 | 处理方法 |
| --- | --- |
| 找不到 `qyg` | 确认终端已激活安装 QYG 的 Python 环境，或使用 `python Tools/ConfigGen/qyg.py` |
| 模块缺少 `DMMotor` / `DJIMotor` | 根据提示运行 `qyg add DMMotor` 或 `qyg add DJIMotor`，QYG 不会自动改写清单 |
| 串口冲突 / 重复发布者 / 未知消息 | 检查当前 `Config/modules/<名称>.yaml` 的 `hardware` 与 `transport` 配置 |
| `chassis.calibration_confirmed` 为 `false` | 这是允许保留的安全默认状态，完成实车标定前请保留该值 |
| 存在多个构建目录 | 给 `qyg status` 加上 `--build` 指定目标目录 |
| 构建找不到 PyYAML | 核对 CMake 缓存中的 `H7_PYTHON_EXECUTABLE`，指向装有 PyYAML 的解释器 |

参数、清单与板级检查通过后，仍需在实机上验证接线、方向、限幅和控制效果。
