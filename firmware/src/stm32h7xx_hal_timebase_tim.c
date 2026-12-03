/**
 * @file    stm32h7xx_hal_timebase_tim.c
 * @brief   HAL time base on TIM6 (1 ms), because SysTick belongs to FreeRTOS
 *
 * Same file STM32CubeMX generates when SYS > Timebase Source = TIM6.
 * HAL_InitTick() is weak in the HAL; this version overrides it.
 */

#include "stm32h7xx_hal.h"

static TIM_HandleTypeDef htim6;

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    RCC_ClkInitTypeDef clkconfig;
    uint32_t           latency;
    uint32_t           timclock;

    if (TickPriority >= (1UL << __NVIC_PRIO_BITS)) {
        return HAL_ERROR;
    }
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, TickPriority, 0U);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    uwTickPrio = TickPriority;

    __HAL_RCC_TIM6_CLK_ENABLE();
    HAL_RCC_GetClockConfig(&clkconfig, &latency);

    /* APB1 prescaler is /1 here, so TIM6 runs at PCLK1 */
    timclock = HAL_RCC_GetPCLK1Freq();
    if (clkconfig.APB1CLKDivider != RCC_APB1_DIV1) {
        timclock *= 2U;
    }

    /* 1 MHz counter, 1000 counts -> 1 ms update interrupt */
    htim6.Instance               = TIM6;
    htim6.Init.Prescaler         = (timclock / 1000000U) - 1U;
    htim6.Init.Period            = (1000000U / 1000U) - 1U;
    htim6.Init.ClockDivision     = 0;
    htim6.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim6) != HAL_OK) {
        return HAL_ERROR;
    }
    return HAL_TIM_Base_Start_IT(&htim6);
}

void HAL_SuspendTick(void)
{
    __HAL_TIM_DISABLE_IT(&htim6, TIM_IT_UPDATE);
}

void HAL_ResumeTick(void)
{
    __HAL_TIM_ENABLE_IT(&htim6, TIM_IT_UPDATE);
}

void TIM6_DAC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim6);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        HAL_IncTick();
    }
}
