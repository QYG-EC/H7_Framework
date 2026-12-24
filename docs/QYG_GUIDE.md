# QYG 使用手册

**只想改已有参数？** 先用 `qyg status` 确认目标模块已编入固件，再改 [robot_params.yaml](../Config/robot_params.yaml)，运行 `qyg check`，重新构建并烧录。日常调值不用执行 `sync`。

## 命令速查

| 什么时候用 | 命令 | 会改什么 |
| --- | --- | --- |
| 新电脑装好开发环境 | `qyg doctor` | 只读检查工具链 |
| 确认板型、构建目录、应用开关和生成状态 | `qyg status` | 只读 |
| 修改参数后排查错误 | `qyg check` | 只读检查参数与 Schema |
| 在配置头中新增字段 | `qyg sync` | 补齐参数 YAML，更新编辑器 Schema |
| CubeMX 重新生成或板级绑定变化后 | `qyg board check` | 只读检查硬件资源和工程集成 |
| 确认硬件资源变化符合预期后 | `qyg board sync` | 更新 [board_resources.yaml](../Config/board_resources.yaml) |
| 需要单独查看生成结果 | `qyg gen build/qyg-preview` | 将 C++ 配置头写到指定目录，正常构建由 CMake 调用 |

## 第一次使用

在仓库根目录打开终端，激活 Python 3.9+ 虚拟环境，执行以下命令。

```sh
python -m pip install -e Tools/ConfigGen
qyg doctor
qyg status
qyg check
qyg board check
```

安装会带上 PyYAML。命令会从当前目录向上查找所属项目。同一 Python 环境只需安装一次，移动或删除安装源目录后需要重新安装。已安装 PyYAML 时也可以用 `python Tools/ConfigGen/qyg.py check` 代替 `qyg check`，其他子命令同理。

首次配置构建目录见 [环境与构建](../README.md#环境与构建)。下文以已经配置好的 `build/SingleBoard` 为例。使用 Debug 预设的队员把路径替换为 `build/Debug`，使用 IDE 时沿用当前选中的构建目录。

## 场景一　改了云台参数，怎么确认会生效？

先执行 `qyg status --build build/SingleBoard`。如果看到下面的输出，当前固件没有包含云台模块。

```text
gimbal     参数已配置 | 固件未编入 (H7_APP_GIMBAL)
```

先核对板型和应用开关。确认目标模块已编入后，在 [robot_params.yaml](../Config/robot_params.yaml) 的现有 `gimbal` 节中找到 `yaw_angle_kp`。下面只展示字段位置，请保留同级其他参数。示例值不代表实车推荐值。

```yaml
gimbal:
  yaw_angle_kp: 8.0
```

修改并保存后执行以下命令。

```sh
qyg check
cmake --build build/SingleBoard
qyg status --build build/SingleBoard
```

确认生成头已同步，再烧录该构建目录里的固件。参数在编译时写入固件，修改本机 YAML 不会实时改变板上的参数。不要直接编辑 `generated/` 下的头文件。

## 场景二　新增一个可调参数

以云台为例。假设要增加角度环微分增益，先确认字段不存在，在 [Gimbal_Config.hpp](../User_File/Application/Gimbal/Gimbal_Config.hpp) 的配置结构体中加入带默认值的成员，例如 `float yaw_angle_kd = 0.0f;`。

```sh
qyg sync
git diff -- Config/robot_params.yaml Config/robot_params.schema.json
qyg check
```

检查新字段是否出现在预期位置，原有调参值和注释是否保留。随后在控制逻辑中读取该字段，再构建验证。只新增字段不会自动改变控制算法。

已有 YAML 值不会被新的 C++ 默认值覆盖。改名或删除字段时请手动迁移旧键。字段类型、单位和各模块的配置入口见 [Application 配置与调参](../User_File/Application/README.md#配置与调参)。

## 场景三　CubeMX 重新生成了代码

1. 执行 `git status --short` 和 `qyg board check`，先检查是否出现额外的默认任务、重复 USB 初始化、FDCAN 内存重叠或 DMA 冲突。
2. 如果有错误，先修复对应的硬件配置或框架绑定。若仅提示资源清单过期，确认变化符合预期后再同步。首次缺少清单时也执行下面的命令。

```sh
qyg board sync
git diff -- Config/board_resources.yaml
qyg board check
cmake --build build/SingleBoard
```

新建的清单尚未跟踪时，直接打开文件核对内容。`board sync` 不会反向修改 IOC 或替你修复资源冲突。更完整的步骤见 [CubeMX 协作指南](CUBEMX_WORKFLOW.md)。

CMake 默认开启 `H7_ENABLE_BOARD_CHECK`，每次构建固件都执行板级检查。缺少资源清单会阻止构建，已有清单过期时仅提示警告。检查不会自动改写清单。

## 常见提示怎么处理

| 提示或现象 | 处理方法 |
| --- | --- |
| 找不到 `qyg` | 确认终端已激活安装 QYG 的 Python 环境，或使用前面的脚本入口 |
| 存在多个构建目录 | 给 `qyg status` 加上 `--build` 指定目标目录 |
| `Config/robot_params.yaml:7:17: error` | 打开第 7 行第 17 列，按后面的字段路径检查类型、范围或拼写。行列号仅作示例 |
| `chassis.calibration_confirmed` 为 `false` | 这是允许保留的安全状态，底盘输出保持禁止。完成实车标定前请保留该值 |
| `defaultTask` 或 USB 重复初始化 | 检查 CubeMX 任务列表。由 `Board_CreateTasks()` 统一创建任务，USB 初始化保留在 `Transport_Task` |
| 命令行检查通过，构建却找不到 PyYAML | 核对 CMake 缓存中的 `H7_PYTHON_EXECUTABLE`，让它指向装有 PyYAML 的解释器 |

参数与板级检查通过后，仍需在实机上验证接线、方向、限幅和控制效果。
