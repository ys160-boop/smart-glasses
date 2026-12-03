/**
 * @file    rtos_delay.c
 * @brief   Make HAL_Delay() yield the CPU once FreeRTOS is running
 *
 * The sensor drivers use HAL_Delay() for datasheet timing (the MAX32664
 * command protocol waits 10-20 ms per transfer, ~100 ms per sample read).
 * HAL's default HAL_Delay() busy-waits on the tick, which would keep a
 * lower-priority task spinning on the CPU. HAL_Delay() is weak in the
 * HAL, so this override sleeps the calling task instead, letting the
 * other tasks run. Before the scheduler starts (sensor init in main),
 * it falls back to the original busy-wait.
 */

#include "stm32h7xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

void HAL_Delay(uint32_t Delay)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        /* +1 tick: never wait less than requested */
        vTaskDelay(pdMS_TO_TICKS(Delay) + 1U);
        return;
    }

    uint32_t tickstart = HAL_GetTick();
    uint32_t wait = Delay;
    if (wait < HAL_MAX_DELAY) {
        wait += (uint32_t)(uwTickFreq);
    }
    while ((HAL_GetTick() - tickstart) < wait) {
    }
}
