#include "super_cap.h"

#include "bsp_can.h"
#include "daemon.h"
#include "sys_critical.h"
#include "sys_timestamp.h"

#include <algorithm>

Struct_SuperCap_Snapshot SuperCap_Debug{};

namespace
{
class ScopedCritical
{
public:
    ScopedCritical() : primask_(SYS_Enter_Critical())
    {
    }
    ~ScopedCritical()
    {
        SYS_Exit_Critical(primask_);
    }
    ScopedCritical(const ScopedCritical &) = delete;
    ScopedCritical &operator=(const ScopedCritical &) = delete;

private:
    uint32_t primask_;
};

Daemon super_cap_daemon{SuperCapProtocol::kOnlineTimeoutMs};
FDCAN_HandleTypeDef *bound_bus = nullptr;
Struct_SuperCap_Snapshot latest{};
bool has_rx = false;
bool has_tx = false;
bool tx_immediate = false;
uint32_t last_tx_ms = 0U;

uint32_t NowMs()
{
    return static_cast<uint32_t>(SYS_Timestamp_Get_Microsecond() / 1000ULL);
}

void ReceiveCallback(FDCAN_HandleTypeDef *hfdcan,
                     uint32_t id,
                     uint8_t *data,
                     uint32_t len,
                     void *context)
{
    (void) context;
    if (hfdcan != bound_bus || id != SuperCapProtocol::kRxCanId)
    {
        return;
    }

    SuperCapProtocol::Struct_SuperCap_RxFrame frame{};
    if (!SuperCapProtocol::DecodeRx(data, len, frame))
    {
        return;
    }

    const uint32_t now_ms = NowMs();
    const uint32_t now_tick_ms = HAL_GetTick();
    {
        const ScopedCritical lock;
        latest.raw_error_code = frame.raw_error_code;
        latest.fault_mask = frame.fault_mask;
        latest.output_enabled = frame.output_enabled;
        latest.chassis_power_w = frame.chassis_power_w;
        latest.chassis_power_limit_w = frame.chassis_power_limit_w;
        latest.cap_energy_raw = frame.cap_energy_raw;
        latest.cap_energy_ratio = frame.cap_energy_ratio;
        latest.received_ms = now_ms;
        latest.received_tick_ms = now_tick_ms;
        ++latest.rx_sequence;
        has_rx = true;
    }
    super_cap_daemon.Feed();
}

uint16_t SanitizePowerLimit(uint16_t referee_power_limit_w, bool referee_valid)
{
    if (!referee_valid)
    {
        return SuperCapProtocol::kDefaultPowerLimitW;
    }
    return std::clamp(referee_power_limit_w,
                      SuperCapProtocol::kMinPowerLimitW,
                      SuperCapProtocol::kMaxPowerLimitW);
}

uint16_t SanitizeEnergyBuffer(uint16_t referee_energy_buffer_j, bool referee_valid, bool buffer_valid)
{
    if (!referee_valid || !buffer_valid)
    {
        return SuperCapProtocol::kDefaultEnergyBufferJ;
    }
    return std::min(referee_energy_buffer_j, SuperCapProtocol::kMaxEnergyBufferJ);
}
} // namespace

bool SuperCap_Init(FDCAN_HandleTypeDef *hfdcan)
{
    if (bound_bus != nullptr)
    {
        return bound_bus == hfdcan;
    }
    if (hfdcan == nullptr)
    {
        return false;
    }

    if (!BSP_CAN_RegisterCallback(SuperCapProtocol::kRxCanId, hfdcan, ReceiveCallback, nullptr))
    {
        return false;
    }

    if (!DaemonManager::Register(super_cap_daemon))
    {
        BSP_CAN_UnregisterCallbackEx(SuperCapProtocol::kRxCanId, CAN_ID_STANDARD, hfdcan, nullptr);
        return false;
    }

    const ScopedCritical lock;
    bound_bus = hfdcan;
    latest = {};
    latest.enable_dcdc_requested = true;
    has_rx = false;
    has_tx = false;
    tx_immediate = true;
    last_tx_ms = 0U;
    return true;
}

void SuperCap_SetEnable(bool enable_dcdc)
{
    const ScopedCritical lock;
    if (latest.enable_dcdc_requested != enable_dcdc)
    {
        latest.enable_dcdc_requested = enable_dcdc;
        tx_immediate = true;
    }
}

bool SuperCap_SendCommand(bool enable_dcdc,
                          uint16_t referee_power_limit_w,
                          uint16_t referee_energy_buffer_j,
                          bool system_restart)
{
    FDCAN_HandleTypeDef *bus = nullptr;
    {
        const ScopedCritical lock;
        bus = bound_bus;
    }
    if (bus == nullptr)
    {
        return false;
    }

    Struct_CAN_Tx_Msg msg{};
    msg.hfdcan = bus;
    msg.id = SuperCapProtocol::kTxCanId;
    msg.len = 8U;
    msg.id_type = CAN_ID_STANDARD;
    SuperCapProtocol::EncodeTx(enable_dcdc,
                               system_restart,
                               referee_power_limit_w,
                               referee_energy_buffer_j,
                               msg.data);

    const bool submitted = system_restart ? CAN_Tx_Submit(&msg) : CAN_Tx_Perform(&msg);

    const ScopedCritical lock;
    if (submitted)
    {
        ++latest.tx_sequence;
        latest.last_tx_power_limit_w = referee_power_limit_w;
        latest.last_tx_energy_buffer_j = referee_energy_buffer_j;
    }
    else
    {
        ++latest.tx_fail_count;
    }
    return submitted;
}

bool SuperCap_RequestRestart(void)
{
    uint16_t limit_w = 0U;
    uint16_t buffer_j = 0U;
    {
        const ScopedCritical lock;
        if (bound_bus == nullptr)
        {
            return false;
        }
        limit_w = latest.last_tx_power_limit_w != 0U
                      ? latest.last_tx_power_limit_w
                      : SuperCapProtocol::kDefaultPowerLimitW;
        buffer_j = latest.last_tx_power_limit_w != 0U
                       ? latest.last_tx_energy_buffer_j
                       : SuperCapProtocol::kDefaultEnergyBufferJ;
    }
    return SuperCap_SendCommand(false, limit_w, buffer_j, true);
}

void SuperCap_Poll(uint16_t referee_power_limit_w,
                   uint16_t referee_energy_buffer_j,
                   bool referee_valid,
                   bool buffer_valid)
{
    const uint32_t now_ms = NowMs();
    bool should_send = false;
    bool enable_dcdc = false;
    {
        const ScopedCritical lock;
        if (bound_bus == nullptr)
        {
            return;
        }
        should_send = !has_tx || tx_immediate ||
                      (now_ms - last_tx_ms >= SuperCapProtocol::kTxPeriodMs);
        enable_dcdc = latest.enable_dcdc_requested;
    }
    if (!should_send)
    {
        return;
    }

    const uint16_t limit_w = SanitizePowerLimit(referee_power_limit_w, referee_valid);
    const uint16_t buffer_j = SanitizeEnergyBuffer(referee_energy_buffer_j, referee_valid, buffer_valid);

    if (SuperCap_SendCommand(enable_dcdc, limit_w, buffer_j, false))
    {
        const ScopedCritical lock;
        has_tx = true;
        last_tx_ms = now_ms;
        if (latest.enable_dcdc_requested == enable_dcdc)
        {
            tx_immediate = false;
        }
    }
}

Struct_SuperCap_Snapshot SuperCap_GetSnapshot(void)
{
    Struct_SuperCap_Snapshot snapshot{};
    bool initialized = false;
    bool rx_seen = false;
    {
        const ScopedCritical lock;
        snapshot = latest;
        initialized = bound_bus != nullptr;
        rx_seen = has_rx;
    }
    snapshot.initialized = initialized;
    snapshot.online = initialized && super_cap_daemon.IsOnline();
    snapshot.valid = snapshot.online && rx_seen;
    return snapshot;
}

void SuperCap_UpdateDebug(void)
{
    SuperCap_Debug = SuperCap_GetSnapshot();
}
