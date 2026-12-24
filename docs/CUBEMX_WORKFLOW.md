# CubeMX 与 H7_Framework 协作指南

**调 PID、改标定值、增加已有外设上的设备时，通常无需打开 CubeMX。** 需要改引脚、时钟、外设模式、DMA 或中断配置时，再打开 [H7_BSP.ioc](../H7_BSP.ioc)。

## 1. 先确定改动入口

| 要做的事 | 从哪里改 | 需要重新生成 CubeMX 代码吗 |
| --- | --- | --- |
| 调整已有 PID、限幅或标定参数 | [Config/robot_params.yaml](../Config/robot_params.yaml) | 否 |
| 新增可调参数 | Application 的配置头，例如 [Gimbal_Config.hpp](../User_File/Application/Gimbal/Gimbal_Config.hpp) | 否 |
| 在已有 CAN 总线上接入新电机 | Device、Application 与 [BoardConfig](../User_Config/Board/board_config.h) | 总线配置不变时无需生成 |
| 调整任务栈、优先级或板型任务列表 | [板级任务配置](../User_Config/Board/) | 否 |
| 选择板型、应用开关、源码与头文件路径 | [根 CMakeLists.txt](../CMakeLists.txt) 和当前构建配置 | 否 |
| 启用新串口、调整 DMA、NVIC 或时钟树 | CubeMX 中的 `.ioc`，再核对 BSP 与板级绑定 | 是 |
| 升级 STM32Cube 固件包 | 在独立分支迁移 `.ioc` 并检查生成差异 | 是 |

## 2. 生成代码和框架如何衔接

```text
H7_BSP.ioc → CubeMX → Core / Drivers / Middlewares / USB_DEVICE
                         │
                         ├─ System_Init() → 板级资源与设备初始化
                         └─ MX_FREERTOS_Init() → Board_CreateTasks() → 各板型任务

Application 配置头 → qyg sync → YAML 与编辑器 Schema
                                 │
                                 └─ CMake 构建时生成 constexpr 配置头
```

- **CubeMX** 维护硬件初始化、HAL、FreeRTOS 基础配置和 `cmake/stm32cubemx/`。在生成文件中只通过 `USER CODE BEGIN/END` 区域接入框架，避免把业务逻辑写进生成文件。
- **框架** 在 [System_Init()](../User_File/System/Init/Init.cpp) 中按板型初始化资源。BSP 管总线与回调，Device 管协议与反馈，Application 管控制逻辑，Task 管周期调度。
- **FreeRTOS** 使用官方 `port.c`。在 [freertos.c](../Core/Src/freertos.c) 的 `RTOS_THREADS` 用户区调用 `Board_CreateTasks()`。公共任务属性见 [board_tasks_common.c](../User_Config/Board/board_tasks_common.c)，单板创建列表见 [board_tasks_single.c](../User_Config/Board/board_tasks_single.c)。
- **CMake** 将生成代码和框架源码组合起来，接入 [堆分区](../User_Config/FreeRTOS_Patch/heap_regions_patched.c)、[链接脚本](../User_Config/Linker/h7_memory.ld) 和独立的 [SEGGER RTT](../SEGGER_RTT/)。无需修改 FreeRTOS 内核来使用 RTT。

## 3. 日常开发

以下命令从仓库根目录执行。安装方法见 [环境与构建](../README.md#环境与构建)。示例沿用已配置的 `build/SingleBoard`，其他开发环境请使用当前选定的构建目录。

### 调整已有参数

修改 YAML 后执行以下命令。先确认配置和板型，再校验、构建。

```sh
qyg status
qyg check
cmake --build build/SingleBoard
```

`qyg check` 只读检查参数和 Schema。构建会生成配置头，日常调值不用执行 `qyg sync`，也不用手改生成头。

### 新增参数

1. 在对应模块的配置头中声明字段、类型和默认值，在控制逻辑中使用该字段。
2. 执行 `qyg sync`，检查 YAML 补入的字段和 Schema 差异，确认已有调参值保留。
3. 按需修改 YAML，执行上面的校验与构建。详细约定见 [配置与调参](../User_File/Application/README.md#配置与调参)。

### 新增串口

1. 在 CubeMX 配置 UART、GPIO 复用、波特率和 NVIC。使用 DMA 接收时配置 RX DMA，并检查资源冲突。
2. 保存 `.ioc`，执行 **Generate Code**，检查生成的句柄、初始化调用、DMA 绑定和中断入口。
3. 按 [BSP 指南](../User_File/Middleware/BSP/README.md) 接入串口管理，在对应板型绑定设备。已经由设备单独管理的串口避免重复注册。
4. 按下一节检查构建结果，上板验证收发、掉线与恢复。

## 4. 每次重新生成后

**先检查任务和 USB 初始化。** 本次迁移曾自动添加 `defaultTask`，它会额外申请 4 KiB 任务栈，并与 [Transport_Task](../User_File/Task/TransportTask.cpp) 重复调用 `MX_USB_DEVICE_Init()`。即使编译成功也可能存在这个问题。

```sh
git status --short
git diff -- H7_BSP.ioc Core/Src/main.c Core/Src/freertos.c cmake/stm32cubemx/CMakeLists.txt
git grep -nE 'defaultTask|StartDefaultTask|Board_CreateTasks\(|MX_USB_DEVICE_Init\(' -- H7_BSP.ioc Core/Src User_File/Task
```

- [ ] `.ioc` 没有意外新增的 `FREERTOS.Tasks01=defaultTask,...`。若出现，在 CubeMX 的任务列表中删除该任务，重新生成并复查。
- [ ] `main.c` 保留 `System_Init()` 和 `MX_FREERTOS_Init()`，板级任务仅创建一次。
- [ ] 使用框架 USB 的板型只由 `Transport_Task` 初始化 USB。区分函数声明、定义和实际调用。
- [ ] CMake 包含 CMSIS-RTOS V2 头文件路径、官方 `port.c`、`heap_5.c` 和框架堆分区文件。
- [ ] 核对外设参数、DMA、NVIC、MPU 和 Cache。改动 FDCAN 时检查各控制器的 Message RAM 区间没有重叠。
- [ ] 检查新生成的链接脚本是否与已有文件仅大小写不同，避免跨平台检出冲突。

重新配置并编译当前板型，保留现有构建选项。

```sh
cmake -S . -B build/SingleBoard
cmake --build build/SingleBoard
git diff --check
```

- [ ] 构建日志选择 `User_Config/Linker/h7_memory.ld`。核对 map 中的 Flash、DTCM、RAM_D1 和 DMA 缓冲区。默认堆为 48 KiB DTCM 加 16 KiB RAM_D1，以当前 CMake 配置为准。
- [ ] 检查新增文件和差异。区分生成器格式变化与手写改动，避免批量格式化第三方库。
- [ ] 实机检查任务创建、栈余量、调度周期、USB 枚举、CAN 收发、IMU 更新和 RTT。电机输出保持安全默认状态，直至完成接线、方向与参数核对。

## 5. 日常重新生成与版本升级

日常打开旧工程遇到迁移提示时选 **Continue**，保持原固件包。当前版本记录见 [CubeMX 与构建边界](../README.md#cubemx-与构建边界)。

计划升级时，先保存可回退的提交并建立独立分支，再选择 **Migrate**。核对 `.ioc` 的 `MxCube.Version`、`ProjectManager.FirmwarePackage` 和 [task.h](../Middlewares/Third_Party/FreeRTOS/Source/include/task.h) 的 `tskKERNEL_VERSION_NUMBER`。完成上面的检查清单，分别记录构建与实机结果。

## 6. 自动化检查命令

以下 QYG 命令已提供，可在仓库根目录直接运行：

| 命令 | 用途 |
| --- | --- |
| `qyg board sync` | 从 `H7_BSP.ioc` 与 `User_Config/Board/*_board_config.cpp` 提取已启用外设、DMA 和板级绑定清单至 [Config/board_resources.yaml](../Config/board_resources.yaml) |
| `qyg board check` | 检查默认任务（`defaultTask`）、启动链、`MX_USB_DEVICE_Init()` 重复调用、FDCAN Message RAM 重叠、DMA 流冲突、板级绑定、CMake/链接脚本集成及资源清单同步状态 |
| `qyg doctor` | 检查 Python、PyYAML、CMake、Ninja 和 GNU Arm 工具链环境 |

CMake 构建默认开启 `H7_ENABLE_BOARD_CHECK=ON`：每次构建自动运行 `check_board_config` 目标执行 `qyg board check`（覆盖 `Core/Src/*.c`、`User_File/Task/*.c*`、`CMakeLists.txt` 与根目录 `*.ld`）。

缺少 `Config/board_resources.yaml` 会阻止构建。请在仓库根目录运行 `qyg board sync`，核对清单差异后重新构建。已有清单过期时仅提示警告。检查不会自动改写清单，也不会强制重新编译未变化的源码。
