/**
 * @file    system_config.h
 * @brief   System-level configuration for STM32H755ZI Smart Glasses
 *
 * Consolidates clock tree, MPU, dual-core boot sync, and
 * low-level peripheral initialization (I2C1, USART3, DMA, GPIO).
 *
 * Clock configuration:
 *   HSI 64 MHz -> SYSCLK (no PLL1)
 *   PLL2 -> SAI1 kernel clock (configured in PeriphCommonClock_Config)
 *
 * Dual-core notes:
 *   STM32H755 has CM7 + CM4. CM7 is the primary core.
 *   HSEM boot synchronization is included but CM4 firmware is optional.
 *   If CM4 flash is empty, CM7 proceeds alone.
 */

#ifndef SYSTEM_CONFIG_H
#define SYSTEM_CONFIG_H

#include "stm32h7xx_hal.h"

/* ---------------- Peripheral handles (extern) ---------------- */

extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart3;

/* ---------------- Initialization functions ---------------- */

/** Configure MPU: D2 SRAM (0x30000000) as non-cacheable for DMA */
void MPU_Config(void);

/** System clock: HSI 64 MHz, no PLL1 */
void SystemClock_Config(void);

/** PLL2 for SAI1 clock source */
void PeriphCommonClock_Config(void);

/** DMA1 clock enable + Stream2 NVIC for SAI */
void MX_DMA_Init(void);

/** I2C1: PB8=SCL, PB9=SDA, 100kHz, shared by BNO055 + MAX32664 */
void MX_I2C1_Init(void);

/** USART3: PB10=TX, PB11=RX, 921600 baud */
void MX_USART3_UART_Init(void);

/** GPIO: LED PB0, RST PC1, MFIO PC0 */
void MX_GPIO_Init(void);

#endif /* SYSTEM_CONFIG_H */
