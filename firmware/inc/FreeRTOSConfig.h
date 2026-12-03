/**
 * @file    FreeRTOSConfig.h
 * @brief   FreeRTOS kernel configuration (STM32H755ZI CM7, 64 MHz HSI)
 *
 * Based on the file STM32CubeMX generates for Middleware > FREERTOS
 * (CMSIS_V2 interface), trimmed to what this firmware uses.
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
  #include <stdint.h>
  extern uint32_t SystemCoreClock;
#endif

#define configUSE_PREEMPTION                     1
#define configSUPPORT_STATIC_ALLOCATION          0
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configCPU_CLOCK_HZ                       (SystemCoreClock)
#define configTICK_RATE_HZ                       ((TickType_t)1000)
#define configMAX_PRIORITIES                     (56)
#define configMINIMAL_STACK_SIZE                 ((uint16_t)128)
#define configTOTAL_HEAP_SIZE                    ((size_t)(32 * 1024))   /* heap_4 */
#define configMAX_TASK_NAME_LEN                  (16)
#define configUSE_16_BIT_TICKS                   0
#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              0
#define configUSE_COUNTING_SEMAPHORES            1
#define configQUEUE_REGISTRY_SIZE                8
#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0
#define configCHECK_FOR_STACK_OVERFLOW           2   /* calls vApplicationStackOverflowHook */
#define configUSE_MALLOC_FAILED_HOOK             1
#define configRECORD_STACK_HIGH_ADDRESS          1

/* Software timers (needed for event-group bit setting from ISRs) */
#define configUSE_TIMERS                         1
#define configTIMER_TASK_PRIORITY                (2)
#define configTIMER_QUEUE_LENGTH                 10
#define configTIMER_TASK_STACK_DEPTH             256

/* API functions included */
#define INCLUDE_vTaskPrioritySet                 1
#define INCLUDE_uxTaskPriorityGet                1
#define INCLUDE_vTaskDelete                      0
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_xTaskDelayUntil                  1
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_xTaskGetSchedulerState           1
#define INCLUDE_uxTaskGetStackHighWaterMark      1
#define INCLUDE_xTaskGetCurrentTaskHandle        1
#define INCLUDE_xEventGroupSetBitFromISR         1
#define INCLUDE_xTimerPendFunctionCall           1

/* ---- Cortex-M interrupt priorities ----
 * STM32H7 implements 4 priority bits (0 = most urgent, 15 = least).
 * Any ISR that calls a FreeRTOS "FromISR" API must have a priority
 * numerically >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5).
 * The SAI DMA interrupt (DMA1_Stream2) is set to 5 for this reason.
 * ISRs at 0-4 are never masked by the kernel, but must not call RTOS APIs. */
#ifdef __NVIC_PRIO_BITS
  #define configPRIO_BITS                        __NVIC_PRIO_BITS
#else
  #define configPRIO_BITS                        4
#endif

#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY       15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY  5

#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* Assert: trap with interrupts off so the debugger shows where */
#define configASSERT(x) \
    if ((x) == 0) { taskDISABLE_INTERRUPTS(); for (;;); }

/* Map the FreeRTOS port handlers onto the CMSIS vector names.
 * SysTick_Handler is defined in stm32h7xx_it.c (calls xPortSysTickHandler). */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler

/* stm32h7xx_it.c provides SysTick_Handler; stop cmsis_os2.c defining another */
#define USE_CUSTOM_SYSTICK_HANDLER_IMPLEMENTATION 1

#endif /* FREERTOS_CONFIG_H */
