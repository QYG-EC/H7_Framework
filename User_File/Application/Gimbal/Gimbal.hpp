#ifndef __GIMBAL_H
#define __GIMBAL_H

#include "Interfaces/GimbalStatus.hpp"
#include "message_types.h"

/** ControlTask 的 1 kHz 入口；状态发布为 100 Hz。 */
void Gimbal_Update(void);

#include "Gimbal_Config.hpp"

/** 仅启动阶段调用一次；复制配置并注册驱动，不等待应答、不置零，灵足异步准备运控模式。 */
bool Gimbal_Init(const Struct_Gimbal_Config& config = Gimbal_Default_Config());
#endif
