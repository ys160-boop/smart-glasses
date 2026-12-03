/**
 * @file    uart_log.c
 * @brief   UART debug logging utility implementation
 *
 * USART3 is shared by every task (text lines) and the audio task
 * (binary packets). Once the scheduler runs, every write goes through
 * one mutex so a text line can never land inside a binary packet.
 * FreeRTOS mutexes use priority inheritance, so a low-priority task
 * holding the UART is boosted while the audio task waits for it.
 */

#include "uart_log.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

static UART_HandleTypeDef *log_uart  = NULL;
static SemaphoreHandle_t   uart_lock = NULL;

static int scheduler_running(void)
{
    return xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
}

void Log_Init(UART_HandleTypeDef *huart)
{
    log_uart = huart;
}

void Log_CreateLock(void)
{
    uart_lock = xSemaphoreCreateMutex();
    configASSERT(uart_lock != NULL);
}

void Log_Lock(void)
{
    if (uart_lock != NULL && scheduler_running()) {
        xSemaphoreTake(uart_lock, portMAX_DELAY);
    }
}

void Log_Unlock(void)
{
    if (uart_lock != NULL && scheduler_running()) {
        xSemaphoreGive(uart_lock);
    }
}

void Log_Print(const char *str)
{
    if (log_uart == NULL) return;
    Log_Lock();
    HAL_UART_Transmit(log_uart, (const uint8_t *)str,
                      (uint16_t)strlen(str), 100);
    Log_Unlock();
}

void Log_Printf(const char *fmt, ...)
{
    if (log_uart == NULL) return;

    char buf[256];              /* on the caller's stack: size task stacks for it */
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len > 0) {
        if (len >= (int)sizeof(buf)) len = sizeof(buf) - 1;
        Log_Lock();
        HAL_UART_Transmit(log_uart, (const uint8_t *)buf,
                          (uint16_t)len, 100);
        Log_Unlock();
    }
}
