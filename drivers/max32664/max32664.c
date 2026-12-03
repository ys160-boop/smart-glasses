/**
 * @file    max32664.c
 * @brief   MAX32664 Biometric Sensor Hub driver implementation
 *
 * Command protocol reference (SparkFun Bio Sensor Hub Library):
 *   - Every write command must be followed by a status byte read
 *   - Command processing delay varies by command (6-500 ms)
 *   - FIFO read: 0x12 0x00 -> num_samples, 0x12 0x01 -> data
 *
 * Verified working configuration (Feb 2026):
 *   Output Mode 0x02 (algo data only), FIFO threshold 1,
 *   sensor MAX30101 enabled, WHRM algorithm mode 1.
 *   Produces: HR (0.1 BPM), SpO2 (0.1%), confidence, algo_state.
 */

#include "max32664.h"
#include <string.h>

/* ---------- Command family bytes ---------- */
#define FAMILY_OUTPUT_MODE      0x10
#define FAMILY_READ_FIFO        0x12
#define FAMILY_SENSOR_ENABLE    0x44
#define FAMILY_ALGO_CONFIG      0x52

/* ---------- Command delays (ms) ---------- */
#define CMD_DELAY_SHORT         45
#define CMD_DELAY_MEDIUM        500
#define CMD_DELAY_LONG          1000

/* ---------- I2C timing ---------- */
#define I2C_CMD_GAP_MS          20   /**< Gap between write and read */
#define I2C_TIMEOUT_MS          1000

/* ================================================================== */
/*  Internal I2C helpers                                               */
/* ================================================================== */

/**
 * @brief Transmit bytes with pre-delay for bus stability
 */
static HAL_StatusTypeDef i2c_write(MAX32664_Handle_t *hdev,
                                   uint8_t *data, uint8_t len)
{
    HAL_Delay(I2C_CMD_GAP_MS);          /* bus is free during the wait */
    if (hdev->bus_lock) hdev->bus_lock();
    HAL_StatusTypeDef ret = HAL_I2C_Master_Transmit(hdev->hi2c, MAX32664_I2C_ADDR,
                                                    data, len, I2C_TIMEOUT_MS);
    if (hdev->bus_unlock) hdev->bus_unlock();
    return ret;
}

/**
 * @brief Receive bytes with pre-delay
 */
static HAL_StatusTypeDef i2c_read(MAX32664_Handle_t *hdev,
                                  uint8_t *data, uint8_t len)
{
    HAL_Delay(I2C_CMD_GAP_MS);          /* bus is free during the wait */
    if (hdev->bus_lock) hdev->bus_lock();
    HAL_StatusTypeDef ret = HAL_I2C_Master_Receive(hdev->hi2c, MAX32664_I2C_ADDR,
                                                   data, len, I2C_TIMEOUT_MS);
    if (hdev->bus_unlock) hdev->bus_unlock();
    return ret;
}

/**
 * @brief Send a command and read the status byte
 *
 * @param hdev      Driver handle
 * @param cmd       Command bytes to send
 * @param cmd_len   Number of command bytes
 * @param delay_ms  Delay before reading status (command processing time)
 * @return Status byte (0x00 = success)
 */
static uint8_t send_command(MAX32664_Handle_t *hdev,
                            uint8_t *cmd, uint8_t cmd_len,
                            uint16_t delay_ms)
{
    if (i2c_write(hdev, cmd, cmd_len) != HAL_OK) {
        hdev->last_error = MAX32664_ERR_I2C;
        return MAX32664_ERR_I2C;
    }

    HAL_Delay(delay_ms);

    uint8_t status = MAX32664_ERR_TIMEOUT;
    if (i2c_read(hdev, &status, 1) != HAL_OK) {
        hdev->last_error = MAX32664_ERR_I2C;
        return MAX32664_ERR_I2C;
    }

    hdev->last_error = status;
    return status;
}

/* ================================================================== */
/*  Public API                                                         */
/* ================================================================== */

void MAX32664_Reset(MAX32664_Handle_t *hdev)
{
    (void)hdev;  /* handle unused — reset is pure GPIO */

    HAL_GPIO_WritePin(MAX32664_RST_PORT, MAX32664_RST_PIN, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(MAX32664_RST_PORT, MAX32664_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(2000);  /* Sensor hub boot time */
}

uint8_t MAX32664_Init(MAX32664_Handle_t *hdev, I2C_HandleTypeDef *hi2c)
{
    MAX32664_Reset(hdev);
    return MAX32664_InitNoReset(hdev, hi2c);
}

uint8_t MAX32664_InitNoReset(MAX32664_Handle_t *hdev, I2C_HandleTypeDef *hi2c)
{
    uint8_t status;

    /* Store I2C handle */
    hdev->hi2c        = hi2c;
    hdev->initialized = 0;
    hdev->bus_lock    = NULL;           /* single-threaded during init */
    hdev->bus_unlock  = NULL;
    hdev->last_error  = 0;
    memset(&hdev->latest, 0, sizeof(MAX32664_Data_t));

    /* Verify I2C connectivity */
    if (HAL_I2C_IsDeviceReady(hi2c, MAX32664_I2C_ADDR, 3, 500) != HAL_OK) {
        hdev->last_error = MAX32664_ERR_I2C;
        return MAX32664_ERR_I2C;
    }

    /*
     * Configuration sequence (verified working):
     *
     * 1. Output mode = Algorithm data only (0x02)
     * 2. FIFO interrupt threshold = 1 sample
     * 3. Enable MAX30101 sensor
     * 4. Enable WHRM/MaximFast algorithm (mode 1)
     */

    /* Step 1: Set output mode */
    uint8_t cmd_output[] = {FAMILY_OUTPUT_MODE, 0x00, MAX32664_OUTPUT_MODE_ALGO};
    status = send_command(hdev, cmd_output, 3, CMD_DELAY_SHORT);
    if (status != MAX32664_OK) return status;

    /* Step 2: FIFO threshold = 1 */
    uint8_t cmd_fifo[] = {FAMILY_OUTPUT_MODE, 0x01, 0x01};
    status = send_command(hdev, cmd_fifo, 3, CMD_DELAY_SHORT);
    if (status != MAX32664_OK) return status;

    /* Step 3: Enable MAX30101 sensor */
    uint8_t cmd_sensor[] = {FAMILY_SENSOR_ENABLE, 0x03, 0x01};
    status = send_command(hdev, cmd_sensor, 3, CMD_DELAY_MEDIUM);
    if (status != MAX32664_OK) return status;

    /* Step 4: Enable WHRM algorithm mode 1 */
    uint8_t cmd_algo[] = {FAMILY_ALGO_CONFIG, 0x02, 0x01};
    status = send_command(hdev, cmd_algo, 3, CMD_DELAY_MEDIUM);
    if (status != MAX32664_OK) return status;

    hdev->initialized = 1;
    return MAX32664_OK;
}

uint8_t MAX32664_ReadSample(MAX32664_Handle_t *hdev)
{
    if (!hdev->initialized) return MAX32664_ERR_I2C;

    /* --- Read number of samples available --- */
    uint8_t cmd_num[] = {FAMILY_READ_FIFO, 0x00};
    uint8_t rx_num[2] = {0xFF, 0xFF};

    if (i2c_write(hdev, cmd_num, 2) != HAL_OK) return MAX32664_ERR_I2C;
    HAL_Delay(10);
    if (i2c_read(hdev, rx_num, 2)   != HAL_OK) return MAX32664_ERR_I2C;

    /* rx_num[0] = status, rx_num[1] = sample count */
    if (rx_num[0] != 0x00 || rx_num[1] == 0) {
        return MAX32664_ERR_UNAVAIL;  /* No data ready */
    }

    /* --- Read one sample (14 bytes max) --- */
    uint8_t cmd_data[] = {FAMILY_READ_FIFO, 0x01};
    uint8_t rx_data[14] = {0};

    if (i2c_write(hdev, cmd_data, 2) != HAL_OK) return MAX32664_ERR_I2C;
    HAL_Delay(10);
    if (i2c_read(hdev, rx_data, 14)  != HAL_OK) return MAX32664_ERR_I2C;

    /* --- Parse algorithm output --- */
    /*
     * Output Mode 0x02 (algo data only):
     *   Byte  0: Status (0x00 = OK)
     *   Byte  1-2: Heart rate (MSB:LSB) in 0.1 BPM
     *   Byte  3: Confidence (0-100)
     *   Byte  4-5: SpO2 (MSB:LSB) in 0.1 %
     *   Byte  6: Algorithm state
     *   Remaining bytes: reserved / extended data
     */
    if (rx_data[0] == 0x00) {
        uint16_t hr_raw   = ((uint16_t)rx_data[1] << 8) | rx_data[2];
        uint16_t spo2_raw = ((uint16_t)rx_data[4] << 8) | rx_data[5];

        hdev->latest.heart_rate    = hr_raw / 10;
        hdev->latest.spo2          = spo2_raw / 10;
        hdev->latest.confidence    = rx_data[3];
        hdev->latest.algo_state    = rx_data[6];
        hdev->latest.status        = rx_data[0];

        /* Simple finger detection: confidence > 0 implies finger present */
        hdev->latest.finger_detect = (rx_data[3] > 0) ? 1 : 0;

        return MAX32664_OK;
    }

    hdev->last_error = rx_data[0];
    return rx_data[0];
}

const MAX32664_Data_t *MAX32664_GetLatest(const MAX32664_Handle_t *hdev)
{
    return &hdev->latest;
}

void MAX32664_SetBusLock(MAX32664_Handle_t *hdev,
                         void (*lock)(void), void (*unlock)(void))
{
    hdev->bus_lock   = lock;
    hdev->bus_unlock = unlock;
}
