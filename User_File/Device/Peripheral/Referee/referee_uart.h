#ifndef REFEREE_UART_H
#define REFEREE_UART_H

#include "referee_protocol_26.h"
#include "usart.h"
#include <stdbool.h>

// 串口由 CubeMX 初始化，协议层只检查所需的 8N1 参数。
static inline bool RefereeUartMatches(const UART_HandleTypeDef *uart, uint32_t baud)
{
    return uart->Init.BaudRate == baud && uart->Init.WordLength == UART_WORDLENGTH_8B &&
           uart->Init.StopBits == UART_STOPBITS_1 && uart->Init.Parity == UART_PARITY_NONE;
}

#endif
