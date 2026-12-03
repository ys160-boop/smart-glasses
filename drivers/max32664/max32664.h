/**
 * @file    max32664.h
 * @brief   MAX32664 Biometric Sensor Hub driver for STM32 HAL
 *
 * Drives the SparkFun Pulse Oximeter & Heart Rate Monitor
 * (MAX32664 + MAX30101) over I2C. Provides heart rate, SpO2,
 * and confidence readings via the on-chip WHRM algorithm.
 *
 * Hardware connections (STM32H755ZI Nucleo-144):
 *   SDA  -> PB9  (I2C1)
 *   SCL  -> PB8  (I2C1)
 *   RST  -> PC1  (GPIO output, active low)
 *   MFIO -> PC0  (GPIO input, optional interrupt)
 *
 * @note    I2C address 0x55 (7-bit), HAL uses 0xAA (8-bit left-shifted).
 */

#ifndef MAX32664_H
#define MAX32664_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

/* ---------------- Configuration ---------------- */

/** I2C address (7-bit = 0x55, left-shifted for HAL) */
#define MAX32664_I2C_ADDR       (0x55 << 1)

/** GPIO pin assignments — change here if your wiring differs */
#define MAX32664_RST_PORT       GPIOC
#define MAX32664_RST_PIN        GPIO_PIN_1
#define MAX32664_MFIO_PORT      GPIOC
#define MAX32664_MFIO_PIN       GPIO_PIN_0

/* ---------------- Status codes ---------------- */

#define MAX32664_OK             0x00
#define MAX32664_ERR_UNAVAIL    0x01    /**< Sensor not available          */
#define MAX32664_ERR_UNRECOG    0x02    /**< Unrecognized command          */
#define MAX32664_ERR_INVALID    0x03    /**< Invalid command value         */
#define MAX32664_ERR_OVERWRITE  0x04    /**< Attempt to overwrite          */
#define MAX32664_ERR_I2C        0xFE    /**< I2C communication error       */
#define MAX32664_ERR_TIMEOUT    0xFF    /**< Timeout / no response         */

/* ---------------- Algorithm modes ---------------- */

/** Output mode: algorithm data only (HR, SpO2, confidence) */
#define MAX32664_OUTPUT_MODE_ALGO       0x02
/** Output mode: sensor + algorithm data */
#define MAX32664_OUTPUT_MODE_SENSOR_ALGO 0x03

/* ---------------- Data structures ---------------- */

/**
 * @brief Heart rate / SpO2 reading from the WHRM algorithm
 */
typedef struct {
    uint16_t heart_rate;    /**< BPM (integer, already divided by 10)    */
    uint16_t spo2;          /**< SpO2 percentage (integer, /10)          */
    uint8_t  confidence;    /**< Algorithm confidence 0-100 %            */
    uint8_t  algo_state;    /**< Algorithm state machine value           */
    uint8_t  finger_detect; /**< 1 = finger detected, 0 = no finger     */
    uint8_t  status;        /**< Raw status byte from the sensor hub     */
} MAX32664_Data_t;

/**
 * @brief Driver handle — stores I2C peripheral and runtime state
 */
typedef struct {
    I2C_HandleTypeDef *hi2c;        /**< Pointer to HAL I2C handle       */
    uint8_t           initialized;  /**< 1 after successful init         */
    uint8_t           last_error;   /**< Last command status byte        */
    MAX32664_Data_t   latest;       /**< Most recent reading             */
    void (*bus_lock)(void);         /**< Optional: take shared I2C bus   */
    void (*bus_unlock)(void);       /**< Optional: release shared I2C bus */
} MAX32664_Handle_t;

/* ---------------- Public API ---------------- */

/**
 * @brief  Initialize the MAX32664 sensor hub
 *
 * Performs hardware reset, verifies I2C connectivity, then
 * configures the WHRM algorithm in BPM mode (HR + SpO2).
 *
 * @param  hdev  Pointer to driver handle (caller allocates)
 * @param  hi2c  Pointer to initialized HAL I2C handle
 * @retval MAX32664_OK on success, error code otherwise
 */
uint8_t MAX32664_Init(MAX32664_Handle_t *hdev, I2C_HandleTypeDef *hi2c);

/**
 * @brief  Same as MAX32664_Init() but without the hardware reset
 *
 * For boards where RST is shared with another device (PC1 also resets
 * the BNO055): the caller pulses the shared line once and waits for the
 * hub's 2 s boot, then configures every device on it.
 */
uint8_t MAX32664_InitNoReset(MAX32664_Handle_t *hdev, I2C_HandleTypeDef *hi2c);

/**
 * @brief  Read one sample from the FIFO
 *
 * Checks how many samples are available, reads one, and
 * populates hdev->latest with the parsed result.
 *
 * @param  hdev  Pointer to initialized driver handle
 * @retval MAX32664_OK if a new sample was read,
 *         MAX32664_ERR_UNAVAIL if FIFO is empty,
 *         error code on communication failure
 */
uint8_t MAX32664_ReadSample(MAX32664_Handle_t *hdev);

/**
 * @brief  Register lock functions for a shared I2C bus
 *
 * The hub needs ~10-20 ms waits between a command and its read. With
 * these set, the driver holds the bus only during each transfer and
 * releases it during the waits, so other devices on the bus (BNO055)
 * are not blocked for the ~100 ms a full read takes.
 */
void MAX32664_SetBusLock(MAX32664_Handle_t *hdev,
                         void (*lock)(void), void (*unlock)(void));

/**
 * @brief  Get the most recent reading (non-blocking)
 *
 * Returns the last successfully parsed sample without
 * performing any I2C transaction.
 *
 * @param  hdev  Pointer to initialized driver handle
 * @return Pointer to the latest data (valid until next ReadSample)
 */
const MAX32664_Data_t *MAX32664_GetLatest(const MAX32664_Handle_t *hdev);

/**
 * @brief  Hardware reset the sensor hub
 *
 * Pulls RST low for 10 ms, then waits 2000 ms for boot.
 * Automatically called by MAX32664_Init().
 *
 * @param  hdev  Pointer to driver handle
 */
void MAX32664_Reset(MAX32664_Handle_t *hdev);

#endif /* MAX32664_H */
