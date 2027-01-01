#include "sentinel_link.hpp"
#include "board_transport.h"
#include "transport_config.h"
#include "bsp_can.h"
#include "bsp_ws2812.h"
#include "message_center.h"
#include "input_state.hpp"
#include "remote_input.hpp"
#include "sentinel_keyboard.hpp"
#include "keyboard_input.hpp"
#include "vtm_26.h"
#include "wfly.h"
#include "Diagnostics.hpp"
#include "Init.h"
#include "Interfaces/GimbalStatus.hpp"
#include "TestHead.hpp"
#include <cassert>

namespace MessageCenter
{
Topic<ChassisFeedback> Chassis_Feedback_Topic;
Topic<INS_State> INS_State_Topic;
}
using namespace Sentinel;
static uint64_t now = 1000000;
static Struct_SBUS_Frame local{};
extern "C" uint64_t SYS_Timestamp_Get_Microsecond(){return now;}
Enum_System_Init_State System_Init_GetState(){return SYSTEM_INIT_READY;}
uint32_t System_Init_GetFailureMask(){return 0;}
FDCAN_HandleTypeDef *TransportConfig_Bus(){static FDCAN_HandleTypeDef bus; return &bus;}
bool SBUS_Init(UART_HandleTypeDef*){return true;}
bool SBUS_ReadLatest(Struct_SBUS_Frame *p){*p=local;return true;}

template<class M> void Check(unsigned id, unsigned schema)
{
    typename M::Payload value{}, out{};
    uint8_t data[64]{}, len{};
    WireHeader h{};
    assert(M::id==id && M::Encode(value,255,2,data,len));
    assert(data[0]==0xA2 && data[1]==(id&63) && data[6]==schema);
    assert(M::Decode(id,data,len,h,out)==DecodeResult::Ok && h.source_age_ms==2 && h.sequence==255);
    assert(M::Decode(id^0x40,data,len,h,out)==DecodeResult::FormatError);
    assert(M::Decode(id,data,len-1,h,out)==DecodeResult::FormatError);
    data[8]^=1;
    assert(M::Decode(id,data,len,h,out)==DecodeResult::CrcError);
}

template<class M> void Inject(typename M::Payload p, uint8_t seq, uint16_t age=0, bool corrupt=false)
{
    uint8_t data[64]{}, len{};
    assert(M::Encode(p,seq,age,data,len));
    if(corrupt) data[8]^=1;
    assert(callbacks[M::id]);
    callbacks[M::id](TransportConfig_Bus(),M::id,data,len,nullptr);
}

int main()
{
    Check<GimbalImu>(0x100,1); Check<DualYaw>(0x101,1); Check<Keyboard>(0x102,1);
    Check<Navigation>(0x103,1); Check<GimbalUi>(0x104,1); Check<PowerBudget>(0x105,1);
    Check<GimbalMotors>(0x106,1); Check<VisionTelemetry>(0x107,1); Check<RemoteChannels>(0x140,1);
    Check<Feedback>(0x141,1); Check<BigYaw>(0x142,1); Check<RefereeCombat>(0x143,2);
    fail_registration=true;
    assert(!BoardTransport_Init());
    for(auto cb:callbacks) assert(!cb);
    fail_registration=false;
    assert(BoardTransport_Init() && RemoteInput_Init() && !BoardTransport_IsOnline());
    ChassisFeedback fb{};
    fb.online=fb.enabled=true;
    WireHeader header{};
#if H7_A2_RX_KEYBOARD
    local.channels[4]=500;
    for(int i=0;i<22;i++){
        local.timestamp_ms=HAL_GetTick();
        ++local.sequence;
        RemoteInput_Update();
        now+=10000;
    }
    assert(InputState_Read().selected==InputSource::Keyboard);
    RemoteChannelsPayload channels{};
    auto &rc=sent[0x140];
    assert(RemoteChannels::Decode(rc.id,rc.data,rc.len,header,channels)==DecodeResult::Ok);
    assert(channels.channels[4]==500 && channels.flags==1);
    KeyboardPayload key{};
    key.flags=1;
    Inject<Keyboard>(key,254,0,true);
    Inject<Keyboard>(key,254,201);
    key.reserved[0]=1;
    Inject<Keyboard>(key,254);
    key.reserved[0]=0;
    BoardTransport_Poll();
    assert(!BoardTransport_IsOnline() && GetStats().crc==1 && GetStats().format==2);
    MessageCenter::Chassis_Feedback_Topic.Publish(fb);
    Inject<Keyboard>(key,255);
    GimbalUiPayload diag{};
    diag.diag_flags=12;
    diag.fault_mask=16;
    Inject<GimbalUi>(diag,255);
    BoardTransport_Poll();
    assert(BoardTransport_IsOnline() && sent[0x141].len==24);
    RemoteInput_Update();
    SentinelKeyboard_Update();
    assert(InputState_Read().keyboard.valid && !InputState_Read().keyboard.chassis.velocity_x_m_s);
    key.keys=1;
    Inject<Keyboard>(key,0);
    Inject<Keyboard>(key,0);
    Inject<Keyboard>(key,255);
    BoardTransport_Poll();
    SentinelKeyboard_Update();
    assert(GetStats().sequence==2 && InputState_Read().keyboard.chassis.velocity_x_m_s>0);
    Diagnostics_Update();
    assert(Diagnostics_Read().peer_valid && Diagnostics_Read().peer_faults==16);
    now+=101000;
    local.timestamp_ms=HAL_GetTick();
    RemoteInput_Update();
    SentinelKeyboard_Update();
    assert(!InputState_Read().keyboard.valid);
    Inject<Keyboard>(key,1);
    MessageCenter::Chassis_Feedback_Topic.Publish(fb);
    BoardTransport_Poll();
    SentinelKeyboard_Update();
    assert(!InputState_Read().keyboard.chassis.velocity_x_m_s);
    for(unsigned n=0;n<17;++n) Inject<Keyboard>(key,n+2);
    now+=221000;
    BoardTransport_Poll();
    assert(GetStats().stale==16 && GetStats().overflow==1);
    Diagnostics_Update();
    assert(!Diagnostics_Read().peer_valid);
    local.channels[4] = -500;
    local.timestamp_ms = HAL_GetTick();
    RemoteInput_Update();
    assert(RemoteInput_IsLinkUsable() && !InputState_Read().remote.valid);
    const auto before_reset = GetStats().received;
    Inject<Keyboard>({}, 0);
    BoardTransport_Poll();
    assert(GetStats().received == before_reset + 1); // 超时后允许对端重建序号。
    Diagnostics_SetMotorOfflineMask(2);
    now += 10000;
    Diagnostics_Update();
    assert(Diagnostics_Read().offline_motors == 2);
    now = 2000000;
    Diagnostics_Update();
    Diagnostics_LedUpdate();
    assert(BSP_WS2812.r && !BSP_WS2812.g && !BSP_WS2812.b);
#else
    assert(!TestHead_Init() && Gimbal_GetStatus() == Gimbal_Status_CONFIG_ERROR);
    RemoteChannelsPayload channels{};
    channels.flags=1;
    channels.channels[4]=500;
    for(int i=0;i<22;i++){
        Inject<RemoteChannels>(channels,i);
        BoardTransport_Poll();
        RemoteInput_Update();
        now+=10000;
    }
    assert(InputState_Read().selected==InputSource::Keyboard);
    ChassisFeedbackPayload feedback{};
    feedback.flags=3;
    Inject<Feedback>(feedback,0,4);
    BoardTransport_Poll();
    assert(MessageCenter::Chassis_Feedback_Topic.ReadWithMeta().timestamp_us==now-4000);
    MessageCenter::INS_State_Topic.Publish({});
    for(int i=0;i<4;++i){
        batch.latest.keyboard=i==3?1:0;
        batch.received=true;
        batch.count=1;
        batch.latest.received_ms=HAL_GetTick();
        batch.frames[0]=batch.latest;
        RemoteInput_Update();
        KeyboardInput_Update();
        now+=1000;
    }
    assert(InputState_Read().keyboard.gimbal.mode == GimbalMode::LOCK);
    KeyboardPayload key{};
    auto &pkt=sent[0x102];
    assert(Keyboard::Decode(pkt.id,pkt.data,pkt.len,header,key)==DecodeResult::Ok && key.keys==1 && key.flags==1);
    Diagnostics_Update();
    assert(sent[0x104].len==24);
    channels.flags=4;
    Inject<RemoteChannels>(channels,22);
    BoardTransport_Poll();
    RemoteInput_Update();
    KeyboardInput_Update();
    assert(!InputState_Read().remote.valid && !InputState_Read().keyboard.valid && !RemoteInput_IsLinkUsable());
    assert(Keyboard::Decode(pkt.id,pkt.data,pkt.len,header,key)==DecodeResult::Ok && !key.flags && !key.keys);
    blocked=true;
    assert(!SendKeyboard({},0) && GetStats().rejected==1);
#endif
    now=4000000;
    assert(Diagnostics_Read().faults&4U);
    Diagnostics_LedUpdate();
    assert(BSP_WS2812.r && BSP_WS2812.g && BSP_WS2812.b);
}
