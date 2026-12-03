/**
 * @file    bno055.h
 * @brief   BNO055 9-axis IMU driver for STM32 HAL
 *
 * Provides Euler angles, accelerometer, and gyroscope data
 * from the Bosch BNO055 in NDOF (9-axis fusion) mode.
 *
 * Hardware connections (STM32H755ZI Nucleo-144):
 *   SDA  -> PB9  (I2C1, shared with MAX32664)
 *   SCL  -> PB8  (I2C1)
 *   RST  -> PC1  (GPIO output, active low)
 *   PS0  -> GND  (I2C mode select — MUST be grounded)
 *   PS1  -> GND  (I2C mode select — MUST be grounded)
 *   VIN  -> 3.3V
 *
 * @note    I2C address 0x28 (7-bit, PS1=0 PS0=0).
 *          Expected chip ID: 0xA0.
 */

#ifndef BNO055_H
#define BNO055_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

/* ---------------- I2C address ---------------- */

/** 7-bit address 0x28 when PS0=GND, PS1=GND; left-shifted for HAL */
#define BNO055_I2C_ADDR         (0x28 << 1)

/** Expected value of the CHIP_ID register */
#define BNO055_CHIP_ID_VALUE    0xA0

/* ---------------- GPIO pins ---------------- */

#define BNO055_RST_PORT         GPIOC
#define BNO055_RST_PIN          GPIO_PIN_1

/* ---------------- Register map (page 0) ---------------- */

#define BNO055_REG_CHIP_ID      0x00
#define BNO055_REG_OPR_MODE     0x3D
#define BNO055_REG_PWR_MODE     0x3E
#define BNO055_REG_SYS_TRIGGER  0x3F
#define BNO055_REG_UNIT_SEL     0x3B
#define BNO055_REG_PAGE_ID      0x07
#define BNO055_REG_CALIB_STAT   0x35

/* Data registers (6 bytes each: LSB, MSB for X, Y, Z) */
#define BNO055_REG_EULER_H_LSB  0x1A   /**< Euler heading LSB        */
#define BNO055_REG_ACCEL_X_LSB  0x08   /**< Linear acceleration LSB  */
#define BNO055_REG_GYRO_X_LSB   0x14   /**< Angular velocity LSB     */

/* ---------------- Operation modes ---------------- */

#define BNO055_MODE_CONFIG      0x00   /**< Configuration mode        */
#define BNO055_MODE_IMU         0x08   /**< Accel + Gyro fusion       */
#define BNO055_MODE_NDOF        0x0C   /**< Full 9-axis fusion        */

/* ---------------- Error codes ---------------- */

#define BNO055_OK               0
#define BNO055_ERR_I2C          1   /**< I2C communication failure   */
#define BNO055_ERR_CHIP_ID      2   /**< Unexpected chip ID          */
#define BNO055_ERR_RESET        3   /**< Post-reset verification fail*/
#define BNO055_ERR_CONFIG       4   /**< Config write / mode readback failed */

/* ---------------- Data structures ---------------- */

/**
 * @brief Euler angle output (degrees)
 *
 * Raw register values are in 1/16 degree units (NDOF mode).
 */
typedef struct {
    float heading;   /**< Yaw   0 ~ 360 degrees   */
    float roll;      /**< Roll  -180 ~ +180        */
    float pitch;     /**< Pitch -90 ~ +90          */
} BNO055_Euler_t;

/**
 * @brief 3-axis vector (used for accel and gyro)
 */
typedef struct {
    float x;
    float y;
    float z;
} BNO055_Vector_t;

/**
 * @brief Calibration status (0 = uncalibrated, 3 = fully calibrated)
 */
typedef struct {
    uint8_t sys;     /**< System calibration   0-3 */
    uint8_t gyro;    /**< Gyroscope cal.       0-3 */
    uint8_t accel;   /**< Accelerometer cal.   0-3 */
    uint8_t mag;     /**< Magnetometer cal.    0-3 */
} BNO055_Calib_t;

/**
 * @brief Driver handle
 */
typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t            initialized;
    BNO055_Euler_t     euler;       /**< Latest Euler reading     */
    BNO055_Vector_t    accel;       /**< Latest accel reading     */
    BNO055_Vector_t    gyro;        /**< Latest gyro reading      */
    BNO055_Calib_t     calib;       /**< Latest calibration status*/
} BNO055_Handle_t;

/* ---------------- Public API ---------------- */

/**
 * @brief  Initialize BNO055 and enter NDOF fusion mode
 *
 * Sequence: HW reset -> verify chip ID -> soft reset ->
 *           set power mode normal -> select page 0 ->
 *           set units (degrees, m/s^2) -> enter NDOF mode.
 *
 * @param  hdev  Pointer to driver handle (caller allocates)
 * @param  hi2c  Pointer to initialized HAL I2C handle
 * @retval BNO055_OK on success
 */
uint8_t BNO055_Init(BNO055_Handle_t *hdev, I2C_HandleTypeDef *hi2c);

/**
 * @brief  Same as BNO055_Init() but without the hardware reset
 *
 * Use when RST is shared (PC1 also resets the MAX32664) and the caller
 * has already pulsed it and waited at least 650 ms. A reset after
 * another device was configured would silently undo that configuration.
 */
uint8_t BNO055_InitNoReset(BNO055_Handle_t *hdev, I2C_HandleTypeDef *hi2c);

/**
 * @brief  Read Euler angles (heading, roll, pitch)
 * @param  hdev  Initialized driver handle
 * @retval BNO055_OK on success
 */
uint8_t BNO055_ReadEuler(BNO055_Handle_t *hdev);

/**
 * @brief  Read accelerometer data (m/s^2)
 * @param  hdev  Initialized driver handle
 * @retval BNO055_OK on success
 */
uint8_t BNO055_ReadAccel(BNO055_Handle_t *hdev);

/**
 * @brief  Read gyroscope data (deg/s)
 * @param  hdev  Initialized driver handle
 * @retval BNO055_OK on success
 */
uint8_t BNO055_ReadGyro(BNO055_Handle_t *hdev);

/**
 * @brief  Read calibration status for all sub-systems
 * @param  hdev  Initialized driver handle
 * @retval BNO055_OK on success
 */
uint8_t BNO055_ReadCalibration(BNO055_Handle_t *hdev);

/**
 * @brief  Hardware reset (RST pin low 10 ms, then wait 700 ms)
 */
void BNO055_Reset(void);

#endif /* BNO055_H */
