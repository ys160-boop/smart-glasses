/**
 * @file    uart_log.c
 * @brief   UART debug logging utility implementation
 */

#include "uart_log.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

static UART_HandleTypeDef *log_uart = NULL;

void Log_Init(UART_HandleTypeDef *huart)
{
    log_uart = huart;
}

void Log_Print(const char *str)
{
    if (log_uart == NULL) return;
    HAL_UART_Transmit(log_uart, (const uint8_t *)str,
                      (uint16_t)strlen(str), 100);
}

void Log_Printf(const char *fmt, ...)
{
    if (log_uart == NULL) return;

    char buf[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len > 0) {
        if (len >= (int)sizeof(buf)) len = sizeof(buf) - 1;
        HAL_UART_Transmit(log_uart, (const uint8_t *)buf,
                          (uint16_t)len, 100);
    }
}
