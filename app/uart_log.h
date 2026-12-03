/**
 * @file    uart_log.h
 * @brief   UART debug logging utility
 *
 * Wraps HAL UART transmit for printf-style debug output.
 * USART3 on PB10 (TX) / PB11 (RX) @ 921600 baud.
 */

#ifndef UART_LOG_H
#define UART_LOG_H

#include "stm32h7xx_hal.h"

/**
 * @brief  Initialize the logging module
 * @param  huart  Pointer to initialized UART handle
 */
void Log_Init(UART_HandleTypeDef *huart);

/**
 * @brief  Print a null-terminated string
 * @param  str  String to transmit
 */
void Log_Print(const char *str);

/**
 * @brief  Printf-style formatted output (max 256 chars)
 * @param  fmt  Format string
 * @param  ...  Variable arguments
 */
void Log_Printf(const char *fmt, ...);

/**
 * @brief  Create the UART mutex. Call after the sensors are initialized
 *         and before the scheduler starts (see main.c for why).
 */
void Log_CreateLock(void);

/**
 * @brief  Take / release exclusive use of the UART.
 *
 * Used by the audio task around a whole binary packet. No-ops
 * before the scheduler starts (boot messages are single-threaded).
 * Do not call Log_Print / Log_Printf while holding the lock.
 */
void Log_Lock(void);
void Log_Unlock(void);

#endif /* UART_LOG_H */
