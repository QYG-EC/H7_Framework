"""Host checks for the real Referee and VTM stream parsers with a stub UART."""
from pathlib import Path
import subprocess
import tempfile
import unittest

TESTS = Path(__file__).resolve().parent
REFEREE = TESTS.parents[1] / "User_File/Device/Peripheral/Referee"

HAL = """
#pragma once
#include <stdint.h>
#include <stddef.h>
#define HAL_OK 0
#define UART_WORDLENGTH_8B 8
#define UART_STOPBITS_1 1
#define UART_PARITY_NONE 0
typedef struct { uint32_t BaudRate, WordLength, StopBits, Parity; } UART_InitTypeDef;
typedef struct { UART_InitTypeDef Init; void *hdmatx; } UART_HandleTypeDef;
uint32_t HAL_GetTick(void);
int HAL_UART_Init(UART_HandleTypeDef *);
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __DMB() ((void)0)
#define __set_PRIMASK(mask) ((void)(mask))
#define SYS_Enter_Critical() __get_PRIMASK()
#define SYS_Exit_Critical(mask) __set_PRIMASK(mask)
#define osDelay(ms) ((void)(ms))
#define UART_BUFFER_SIZE 512
typedef void (*UART_Callback)(uint8_t *, uint16_t);
void UART_Init(UART_HandleTypeDef *, UART_Callback);
uint8_t UART_Transmit_Data(UART_HandleTypeDef *, uint8_t *, uint16_t);
"""


class RefereeTest(unittest.TestCase):
    def test_protocols(self) -> None:
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "usart.h").write_text(HAL)
            for name in ("bsp_uart.h", "sys_critical.h", "cmsis_os.h"):
                (root / name).touch()
            for year in (2026, 2027):
                with self.subTest(year=year):
                    subprocess.run([
                        "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", f"-DH7_REFEREE_PROTOCOL={year}",
                        "-I", root, "-I", REFEREE, TESTS / "referee_test.c", REFEREE / "referee_26.c",
                        REFEREE / "referee_ui_sender.c", REFEREE / "vtm_26.c", REFEREE / "crc_ref.c",
                        "-o", root / "test",
                    ], check=True)
                    subprocess.run([root / "test"], cwd=root, check=True)
