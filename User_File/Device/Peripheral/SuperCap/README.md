# 超级电容 CAN 通信（HKUST RM2024 SuperCapacitorController）

`super_cap.h/.cpp` 实现 [RM2024-SuperCapacitorController](https://github.com/hkustenterprize/RM2024-SuperCapacitorController) 的 Classic CAN 标准帧交互协议（1 Mbps、DLC = 8、小端序），提供帧编解码、周期预算下发、复位指令及基于 `Daemon` 的在线检测快照。

## 报文协议（DLC = 8，小端序）

### 发送：主控 → 超电（标准帧 ID `0x061`）

| 字节 | 字段 | 说明 |
| --- | --- | --- |
| `0` | 控制位域 | bit 0：`enableDCDC`（1 使能，0 关断）；bit 1：`systemRestart`（1 触发超电复位）；bit 2..7 置 0 |
| `1..2` | `feedbackRefereePowerLimit` | `uint16_t`，裁判底盘功率上限（W） |
| `3..4` | `feedbackRefereeEnergyBuffer` | `uint16_t`，裁判缓冲能量（J） |
| `5..7` | `resv1[3]` | 保留，置 0 |

### 接收：超电 → 主控（标准帧 ID `0x051`，超电侧 1 kHz 发送）

| 字节 | 字段 | 说明 |
| --- | --- | --- |
| `0` | `errorCode` | bit 0..6 为故障标志（`0x01` 欠压、`0x02` 过压、`0x04` Buck-Boost 异常、`0x08` 短路、`0x10` 过温、`0x20` 无输入电源、`0x40` 电容异常）；**bit 7（`0x80`）为 `!outputEnabled`**（`0` 表示 DCDC 已开启，`1` 表示已关断） |
| `1..4` | `chassisPower` | `float`（IEEE-754 小端），实测底盘功率（W）；使用 `std::memcpy` 解码并拒绝非有限值 |
| `5..6` | `chassisPowerLimit` | `uint16_t`，超电当前提供的底盘功率上限（W） |
| `7` | `capEnergy` | `uint8_t`，电容剩余能量比 $V_b^2 / V_{\max}^2$ 映射到 `0..255`（对应 `0.0..1.0`） |

## 协议与接口行为约束

- 上游超电固件约束：`feedbackRefereePowerLimit > 250` 会直接关闭超电 DCDC 输出；内部将功率上限限幅在 `[30, 250]` W、缓冲能量限幅在 `[0, 300]` J。
- `enableDCDC` 从 `0` 跳变为 `1`（上升沿）才会重新允许输出；`SuperCap_SetEnable()` 在状态变化时标记立即发送（应在 `SuperCap_Init()` 之后调用，因为 `SuperCap_Init()` 会重置内部状态并将默认请求置为 `true`）。
- `SuperCap_Poll()` 默认每 **100 ms（10 Hz）** 通过 `CAN_Tx_Perform()` 发送周期帧：当 `referee_valid == true` 时将功率上限限幅至 `[30, 250]` W，当 `referee_valid && buffer_valid` 时将缓冲能量限幅至 `[0, 300]` J；`buffer_valid == false` 时缓冲能量使用默认值 `50` J，`referee_valid == false` 时发送安全默认值 `37` W / `50` J。
- `SuperCap_SendCommand()` 直接编码调用方传入的原始参数（不做限幅），`system_restart == true` 时走 `CAN_Tx_Submit()` FIFO，否则走 `CAN_Tx_Perform()` 周期槽。
- `SuperCap_RequestRestart()` 通过 `CAN_Tx_Submit()` 提交一帧 `enableDCDC = 0`、`systemRestart = 1` 的离散复位报文；若尚未发送过有效周期帧，回退发送 `37` W / `50` J，否则复用最近一次下发值。

## 框架集成边界

- 超级电容由 QYG 作为独立可选外设管理：在模块清单的 `peripherals.supercap` 中配置 `{ bus: FDCAN1 }`（设为 `null` 时不编译 `super_cap.cpp`，`H7_MOD_SUPERCAP=0`）。
- 启用后，QYG 会将 `supercap_bus` 写入 [board_config.h](../../../../User_Config/Board/board_config.h)，检查同总线 `0x061`/`0x051` CAN ID 冲突，并在 `Control_Task` 启动阶段自动调用 `SuperCap_Init(BoardConfig_Get().supercap_bus)`。
- 业务在周期任务中调用 `SuperCap_Poll(...)` 下发裁判预算，并通过 `SuperCap_GetSnapshot()` 读取临界区保护的一致性快照（默认未自动接入 `Chassis` 或 `PowerControl` 策略）。
- 静态 `Daemon`（超时门限 **100 ms**）在 `SuperCap_Init()` 时注册到 `DaemonManager`，由现有 100 Hz [StatusTask](../../../Task/StatusTask.cpp) 统一执行 `CheckAll()`；仅在收到 `len == 8` 且 `chassisPower` 为有限值的 `0x051` 报文时喂狗。
- 如需在调试器中观察 `SuperCap_Debug`，由业务任务周期调用 `SuperCap_UpdateDebug()` 刷新，业务逻辑应直接使用 `SuperCap_GetSnapshot()`。

<details>
<summary>例程：初始化、周期下发与快照读取</summary>

```cpp
#include "super_cap.h"

void ChassisSuperCap_Init(void)
{
    (void) SuperCap_Init(&hfdcan1);
}

void ChassisSuperCap_Step(uint16_t referee_power_limit_w,
                          uint16_t referee_energy_buffer_j,
                          bool referee_valid,
                          bool buffer_valid)
{
    SuperCap_Poll(referee_power_limit_w, referee_energy_buffer_j,
                  referee_valid, buffer_valid);

    const Struct_SuperCap_Snapshot cap = SuperCap_GetSnapshot();
    if (cap.valid && cap.output_enabled && cap.fault_mask == SUPERCAP_ERROR_NONE)
    {
        // 使用 cap.chassis_power_w、cap.chassis_power_limit_w、cap.cap_energy_ratio
    }
}
```

</details>

## 验证与局限

- 开发阶段可通过主机编解码与状态机测试核对 `0x061`/`0x051` 报文格式、限幅回退、使能边沿、离线超时与 `Daemon` 喂狗逻辑，并通过固件构建验证编译集成。
- 主机测试与固件编译不能替代实机 CAN 总线波特率、终端电阻、超电硬件使能/复位时序及大功率工况联调。
