#ifndef REFEREE_UART_H
#define REFEREE_UART_H

#include "referee_protocol_26.h"
#include "usart.h"
#include <stdbool.h>

#if H7_REFEREE_PROTOCOL == 2027
// 仅在设备初始化、BSP 启动 RX DMA 之前调用。USART1 可按清单承担任一角色。
static inline bool RefereeConfigureUart(UART_HandleTypeDef *uart, uint32_t baud)
{
    if (uart->Init.BaudRate == baud && uart->Init.WordLength == UART_WORDLENGTH_8B &&
        uart->Init.StopBits == UART_STOPBITS_1 && uart->Init.Parity == UART_PARITY_NONE)
        return true;

    const UART_InitTypeDef original = uart->Init;
    uart->Init.BaudRate = baud;
    uart->Init.WordLength = UART_WORDLENGTH_8B;
    uart->Init.StopBits = UART_STOPBITS_1;
    uart->Init.Parity = UART_PARITY_NONE;
    if (HAL_UART_Init(uart) == HAL_OK)
        return true;

    uart->Init = original;
    return false;
}
#endif

#endif
