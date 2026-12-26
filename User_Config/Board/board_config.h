#ifndef H7_BOARD_CONFIG_H
#define H7_BOARD_CONFIG_H

#include "fdcan.h"
#include "usart.h"

/** 当前构建目标的物理硬件资源；不决定应用源码，也不保存板间通信路由。 */
struct BoardHardware
{
    FDCAN_HandleTypeDef *gimbal_yaw_bus;
    FDCAN_HandleTypeDef *gimbal_pitch_bus;
    FDCAN_HandleTypeDef *chassis_wheel_bus;
    FDCAN_HandleTypeDef *chassis_steer_bus;
    FDCAN_HandleTypeDef *shoot_bus;
    bool imu;
    bool flash;
    bool adc;
    bool power;
    bool indicators;
    bool usb_debug;
    UART_HandleTypeDef *referee_uart; ///< 裁判通信接口；nullptr 表示本板配置未启用。
    UART_HandleTypeDef *vtm_uart; ///< 图传通信接口，由 VTM 独占接收。
    UART_HandleTypeDef *remote_uart; ///< 遥控器 S.BUS 串口；nullptr 表示未启用。
};

const BoardHardware &BoardConfig_Get(void);

#endif
