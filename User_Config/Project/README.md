# 下游项目接入

框架负责 STM32、FreeRTOS、BSP、Device、System 和通用 Application。哨兵工程等独立仓库保留自己的机构代码、控制策略、协议和参数，通过一个 CMake overlay 接入框架。

## 启用项目 overlay

在下游工程的配置命令中传入框架内的 CMake 文件路径。

```sh
cmake -S /path/to/H7_Framework -B build \
  -DH7_PROJECT_CMAKE=/path/to/Sentinel/project.cmake \
  -DH7_MODULE_MANIFEST=dual_chassis
```

`H7_PROJECT_CMAKE` 可以是绝对路径，也可以是相对于框架根目录的路径。overlay 中使用相对路径时，以 overlay 所在目录为基准，因此下游仓库不需要复制框架源码。

## overlay 提供的接口

```cmake
h7_project_add_sources(
    User_File/Application/Sentinel/sentinel_app.cpp
    User_File/Task/Control_Task_Chassis.cpp
)
h7_project_add_includes(User_File/Application/Sentinel)
h7_project_add_compile_definitions SENTINEL_PROJECT=1
h7_project_add_link_libraries sentinel_project_support
```

当项目需要扩展板间传输时，使用传输替换接口。它会先移除框架生成或内置的 Sentinel 传输源，再加入项目源。

```cmake
h7_project_replace_transport_source(User_File/System/Transport/sentinel_transport.cpp)
```

控制任务由框架的 QYG 清单和内置应用组合。历史项目可以继续使用 QYG 清单的 `control.mode: custom`，新项目不需要替换框架控制任务。overlay 适合项目代码位于独立仓库，或需要同时组合多个项目源文件的情况。

overlay 不应直接操作 HAL Handle、DMA 缓冲或框架内部生成目录。项目专有模块由 overlay 加入，通用模块仍由 QYG 清单选择。

