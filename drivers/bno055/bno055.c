/**
 * @file    bno055.c
 * @brief   BNO055 9-axis IMU driver implementation
 *
 * Verified working init sequence (March 2026):
 *   1. HW reset via PC1 (low 10ms, high, wait 700ms)
 *   2. Read chip ID (0xA0), retry up to 5 times
 *   3. CONFIG mode -> soft reset (0x3F = 0x20) -> wait 700ms
 *   4. Re-verify chip ID
 *   5. Power normal, page 0, units = degrees + m/s^2
 *   6. Enter NDOF mode, wait 20ms
 *
 * Euler data format (NDOF mode, degrees):
 *   6 bytes starting at 0x1A: H_LSB, H_MSB, R_LSB, R_MSB, P_LSB, P_MSB
 *   Each value is int16_t in 1/16 degree units.
 */

#include "bno055.h"
#include <string.h>

/* ---------- I2C timeout ---------- */
#define I2C_TIMEOUT  100  /* ms */

/* ================================================================== */
/*  Internal I2C helpers                                               */
/* ================================================================== */

/**
 * @brief Write a single register
 */
static HAL_StatusTypeDef reg_write(BNO055_Handle_t *hdev,
                                   uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return HAL_I2C_Master_Transmit(hdev->hi2c, BNO055_I2C_ADDR,
                                   buf, 2, I2C_TIMEOUT);
}

/**
 * @brief Read one or more consecutive registers
 */
static HAL_StatusTypeDef reg_read(BNO055_Handle_t *hdev,
                                  uint8_t reg, uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef ret;
    ret = HAL_I2C_Master_Transmit(hdev->hi2c, BNO055_I2C_ADDR,
                                   &reg, 1, I2C_TIMEOUT);
    if (ret != HAL_OK) return ret;
    return HAL_I2C_Master_Receive(hdev->hi2c, BNO055_I2C_ADDR,
                                   data, len, I2C_TIMEOUT);
}

/**
 * @brief Parse a 6-byte buffer into three int16_t values
 */
static void parse_3axis(const uint8_t *buf, int16_t *x, int16_t *y, int16_t *z)
{
    *x = (int16_t)((buf[1] << 8) | buf[0]);
    *y = (int16_t)((buf[3] << 8) | buf[2]);
    *z = (int16_t)((buf[5] << 8) | buf[4]);
}

/* ================================================================== */
/*  Public API                                                         */
/* ================================================================== */

void BNO055_Reset(void)
{
    HAL_GPIO_WritePin(BNO055_RST_PORT, BNO055_RST_PIN, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(BNO055_RST_PORT, BNO055_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(700);  /* Datasheet: 650ms minimum boot time */
}

uint8_t BNO055_Init(BNO055_Handle_t *hdev, I2C_HandleTypeDef *hi2c)
{
    BNO055_Reset();
    return BNO055_InitNoReset(hdev, hi2c);
}

uint8_t BNO055_InitNoReset(BNO055_Handle_t *hdev, I2C_HandleTypeDef *hi2c)
{
    uint8_t chip_id = 0;

    hdev->hi2c        = hi2c;
    hdev->initialized = 0;
    memset(&hdev->euler, 0, sizeof(BNO055_Euler_t));
    memset(&hdev->accel, 0, sizeof(BNO055_Vector_t));
    memset(&hdev->gyro,  0, sizeof(BNO055_Vector_t));
    memset(&hdev->calib, 0, sizeof(BNO055_Calib_t));

    /* Step 1: hardware reset is done by BNO055_Init() or by the caller */

    /* Step 2: Read chip ID with retries */
    for (int i = 0; i < 5; i++) {
        if (reg_read(hdev, BNO055_REG_CHIP_ID, &chip_id, 1) == HAL_OK) {
            if (chip_id == BNO055_CHIP_ID_VALUE) break;
        }
        HAL_Delay(100);
    }
    if (chip_id != BNO055_CHIP_ID_VALUE) {
        return BNO055_ERR_CHIP_ID;
    }

    /* Step 3: Enter CONFIG mode */
    if (reg_write(hdev, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG) != HAL_OK)
        return BNO055_ERR_CONFIG;
    HAL_Delay(25);

    /* Step 4: Soft reset */
    /* Not checked: the chip resets as this write completes, so the ACK is
     * not reliable. The chip-ID read below is what verifies the reset. */
    (void)reg_write(hdev, BNO055_REG_SYS_TRIGGER, 0x20);
    HAL_Delay(700);

    /* Step 5: Re-verify chip ID after reset */
    chip_id = 0;
    for (int i = 0; i < 5; i++) {
        if (reg_read(hdev, BNO055_REG_CHIP_ID, &chip_id, 1) == HAL_OK) {
            if (chip_id == BNO055_CHIP_ID_VALUE) break;
        }
        HAL_Delay(100);
    }
    if (chip_id != BNO055_CHIP_ID_VALUE) {
        return BNO055_ERR_RESET;
    }

    /* Step 6: Normal power mode */
    if (reg_write(hdev, BNO055_REG_PWR_MODE, 0x00) != HAL_OK)
        return BNO055_ERR_CONFIG;
    HAL_Delay(10);

    /* Step 7: Select page 0 */
    if (reg_write(hdev, BNO055_REG_PAGE_ID, 0x00) != HAL_OK)
        return BNO055_ERR_CONFIG;

    /* Step 8: Set units — degrees for Euler, m/s^2 for accel */
    if (reg_write(hdev, BNO055_REG_UNIT_SEL, 0x00) != HAL_OK)
        return BNO055_ERR_CONFIG;
    HAL_Delay(10);

    /* Step 9: Enter NDOF (9-axis fusion) mode */
    if (reg_write(hdev, BNO055_REG_OPR_MODE, BNO055_MODE_NDOF) != HAL_OK)
        return BNO055_ERR_CONFIG;
    HAL_Delay(20);

    /* Read back: the chip must really be in NDOF before we report OK */
    uint8_t mode = 0;
    if (reg_read(hdev, BNO055_REG_OPR_MODE, &mode, 1) != HAL_OK ||
        (mode & 0x0F) != BNO055_MODE_NDOF)
        return BNO055_ERR_CONFIG;

    hdev->initialized = 1;
    return BNO055_OK;
}

uint8_t BNO055_ReadEuler(BNO055_Handle_t *hdev)
{
    if (!hdev->initialized) return BNO055_ERR_I2C;

    uint8_t buf[6];
    if (reg_read(hdev, BNO055_REG_EULER_H_LSB, buf, 6) != HAL_OK) {
        return BNO055_ERR_I2C;
    }

    int16_t h, r, p;
    parse_3axis(buf, &h, &r, &p);

    /* NDOF mode: 1 LSB = 1/16 degree */
    hdev->euler.heading = h / 16.0f;
    hdev->euler.roll    = r / 16.0f;
    hdev->euler.pitch   = p / 16.0f;

    return BNO055_OK;
}

uint8_t BNO055_ReadAccel(BNO055_Handle_t *hdev)
{
    if (!hdev->initialized) return BNO055_ERR_I2C;

    uint8_t buf[6];
    if (reg_read(hdev, BNO055_REG_ACCEL_X_LSB, buf, 6) != HAL_OK) {
        return BNO055_ERR_I2C;
    }

    int16_t x, y, z;
    parse_3axis(buf, &x, &y, &z);

    /* Default units: 1 LSB = 1/100 m/s^2 */
    hdev->accel.x = x / 100.0f;
    hdev->accel.y = y / 100.0f;
    hdev->accel.z = z / 100.0f;

    return BNO055_OK;
}

uint8_t BNO055_ReadGyro(BNO055_Handle_t *hdev)
{
    if (!hdev->initialized) return BNO055_ERR_I2C;

    uint8_t buf[6];
    if (reg_read(hdev, BNO055_REG_GYRO_X_LSB, buf, 6) != HAL_OK) {
        return BNO055_ERR_I2C;
    }

    int16_t x, y, z;
    parse_3axis(buf, &x, &y, &z);

    /* Default units: 1 LSB = 1/16 deg/s */
    hdev->gyro.x = x / 16.0f;
    hdev->gyro.y = y / 16.0f;
    hdev->gyro.z = z / 16.0f;

    return BNO055_OK;
}

uint8_t BNO055_ReadCalibration(BNO055_Handle_t *hdev)
{
    if (!hdev->initialized) return BNO055_ERR_I2C;

    uint8_t raw;
    if (reg_read(hdev, BNO055_REG_CALIB_STAT, &raw, 1) != HAL_OK) {
        return BNO055_ERR_I2C;
    }

    /*
     * CALIB_STAT register (0x35):
     *   [7:6] SYS   [5:4] GYR   [3:2] ACC   [1:0] MAG
     *   Each field: 0 = uncalibrated, 3 = fully calibrated
     */
    hdev->calib.sys   = (raw >> 6) & 0x03;
    hdev->calib.gyro  = (raw >> 4) & 0x03;
    hdev->calib.accel = (raw >> 2) & 0x03;
    hdev->calib.mag   =  raw       & 0x03;

    return BNO055_OK;
}
