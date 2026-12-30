#ifndef H7_BOARD_CONFIG_H
#define H7_BOARD_CONFIG_H

#include "fdcan.h"
#include "usart.h"

/** 当前构建目标的板级外设资源；电机接线由 board_motors.h 维护，板间路由由 transport 维护。 */
struct BoardHardware
{
    FDCAN_HandleTypeDef *supercap_bus; ///< 超级电容 CAN 总线；nullptr 表示未启用。
    bool imu;
    bool flash;
    bool adc;
    bool power;
    bool indicators;
    bool dc24_0;
    bool dc24_1;
    bool dc5;
    bool ws2812;
    bool buzzer;
    bool key;
    uint8_t ws2812_rgb[3];
    uint16_t buzzer_hz;
    bool usb_debug;
    float imu_tau_accel_s;
    float imu_rest_min_s;
    float imu_rest_filter_s;
    float imu_rest_gyro_deg_s;
    float imu_rest_accel_m_s2;
    float imu_bias_clip_deg_s;
    bool imu_motion_bias;
    bool imu_rest_bias;
    uint16_t usb_period_ms;
    const volatile float *const *usb_channels;
    uint8_t usb_channel_count;
    bool flash_memory_mapped;
    uint32_t flash_timeout_ms;
    float adc_vref_v;
    float adc_divider_ratio;
    UART_HandleTypeDef *referee_uart; ///< 裁判通信接口；nullptr 表示本板配置未启用。
    UART_HandleTypeDef *vtm_uart; ///< 图传通信接口，由 VTM 独占接收。
    UART_HandleTypeDef *remote_uart; ///< 遥控器串口；nullptr 表示未启用。
};

const BoardHardware &BoardConfig_Get(void);

#endif
