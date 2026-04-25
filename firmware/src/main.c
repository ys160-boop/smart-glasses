/**
 * @file    main.c
 * @brief   Smart Glasses Multi-Sensor Firmware (STM32H755ZI CM7)
 *
 * Integrates three sensor modules:
 *   1. MAX32664 — PPG heart rate / SpO2 via I2C1
 *   2. BNO055   — 9-axis IMU (Euler angles) via I2C1
 *   3. PCM1808  — 24-bit PCG heart sound via SAI1/I2S + DMA
 *
 * Data output over USART3 (921600 baud, PB10 TX / PB11 RX):
 *   HR,<ms>,<bpm>,<spo2>,<confidence>          (every 500 ms)
 *   IMU,<ms>,<heading>,<roll>,<pitch>           (every 200 ms)
 *   PCG binary packets: 0xAA 0x55 + len + int32[]  (continuous 8 kHz)
 *
 * Boot sequence:
 *   MPU -> HAL_Init -> Clocks -> GPIO -> DMA -> UART -> I2C -> SAI
 *
 * @note    This is a CM7-only firmware. The HSEM dual-core boot
 *          synchronization is handled in system_stm32h7xx.c (SystemInit).
 *          If CM4 firmware is not present, CM7 runs standalone.
 */

#include "stm32h7xx_hal.h"
#include "system_config.h"
#include "max32664.h"
#include "bno055.h"
#include "pcm1808.h"
#include "uart_log.h"

/* ================================================================== */
/*  Sensor handles                                                     */
/* ================================================================== */

static MAX32664_Handle_t ppg;
static BNO055_Handle_t   imu;
static PCM1808_Handle_t  pcg;

/* ================================================================== */
/*  Sensor status flags                                                */
/* ================================================================== */

static uint8_t ppg_ok = 0;
static uint8_t imu_ok = 0;
static uint8_t pcg_ok = 0;

/* ================================================================== */
/*  Timing intervals (ms)                                              */
/* ================================================================== */

#define PPG_INTERVAL_MS     500   /**< Heart rate polling interval    */
#define IMU_INTERVAL_MS     200   /**< IMU Euler angle read interval  */
#define STATUS_INTERVAL_MS  5000  /**< Status report interval         */

/* ================================================================== */
/*  Main entry point                                                   */
/* ================================================================== */

int main(void)
{
    /* ---- Low-level init ---- */
    MPU_Config();
    HAL_Init();
    SystemClock_Config();
    PeriphCommonClock_Config();

    /* ---- Peripheral init (order matters: DMA before SAI) ---- */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART3_UART_Init();
    MX_I2C1_Init();

    /* ---- Logging ---- */
    Log_Init(&huart3);

    Log_Print("\r\n");
    Log_Print("# =============================================\r\n");
    Log_Print("#  Smart Glasses Multi-Sensor Firmware\r\n");
    Log_Print("#  MCU: STM32H755ZI (CM7 @ 64 MHz HSI)\r\n");
    Log_Print("# =============================================\r\n");
    Log_Print("#\r\n");

    /* ---- Initialize sensors ---- */

    /* 1. PPG — MAX32664 (I2C 0x55) */
    Log_Print("# [PPG] Initializing MAX32664...\r\n");
    if (MAX32664_Init(&ppg, &hi2c1) == MAX32664_OK) {
        ppg_ok = 1;
        Log_Print("# [PPG] MAX32664 OK\r\n");
    } else {
        Log_Printf("# [PPG] MAX32664 FAILED (err=0x%02X)\r\n", ppg.last_error);
    }

    /* 2. IMU — BNO055 (I2C 0x28) */
    Log_Print("# [IMU] Initializing BNO055...\r\n");
    uint8_t imu_ret = BNO055_Init(&imu, &hi2c1);
    if (imu_ret == BNO055_OK) {
        imu_ok = 1;
        Log_Print("# [IMU] BNO055 OK (NDOF mode)\r\n");
    } else {
        Log_Printf("# [IMU] BNO055 FAILED (err=%d)\r\n", imu_ret);
    }

    /* 3. PCG — PCM1808 via SAI1 */
    Log_Print("# [PCG] Initializing PCM1808 SAI...\r\n");
    if (PCM1808_Init(&pcg, &huart3, NULL) == PCM1808_OK) {
        if (PCM1808_Start(&pcg) == PCM1808_OK) {
            pcg_ok = 1;
            Log_Print("# [PCG] PCM1808 SAI DMA running\r\n");
        } else {
            Log_Print("# [PCG] DMA start FAILED\r\n");
        }
    } else {
        Log_Print("# [PCG] SAI init FAILED\r\n");
    }

    /* ---- Summary ---- */
    Log_Print("#\r\n");
    Log_Printf("# Sensors: PPG=%s  IMU=%s  PCG=%s\r\n",
               ppg_ok ? "OK" : "FAIL",
               imu_ok ? "OK" : "FAIL",
               pcg_ok ? "OK" : "FAIL");
    Log_Print("# Starting data collection...\r\n");
    Log_Print("#\r\n");

    /* ---- Timing trackers ---- */
    uint32_t start_tick     = HAL_GetTick();
    uint32_t last_ppg_tick  = 0;
    uint32_t last_imu_tick  = 0;
    uint32_t last_stat_tick = 0;

    /* ================================================================ */
    /*  Main loop                                                        */
    /* ================================================================ */
    while (1)
    {
        uint32_t now = HAL_GetTick();
        uint32_t elapsed = now - start_tick;

        /* ---- PCG: process DMA half/full buffers (highest priority) ---- */
        if (pcg_ok)
        {
            int32_t *buf = PCM1808_GetBuffer();

            if (pcg.half_cplt) {
                pcg.half_cplt = 0;
                PCM1808_ProcessHalf(&pcg, &buf[0]);
            }
            if (pcg.full_cplt) {
                pcg.full_cplt = 0;
                PCM1808_ProcessFull(&pcg, &buf[PCM1808_HALF_WORDS]);
            }
        }

        /* ---- PPG: read heart rate every 500 ms ---- */
        if (ppg_ok && (now - last_ppg_tick >= PPG_INTERVAL_MS))
        {
            last_ppg_tick = now;

            if (MAX32664_ReadSample(&ppg) == MAX32664_OK) {
                const MAX32664_Data_t *d = MAX32664_GetLatest(&ppg);
                Log_Printf("HR,%lu,%d,%d,%d\r\n",
                           elapsed,
                           d->heart_rate,
                           d->spo2,
                           d->confidence);
            }
        }

        /* ---- IMU: read Euler angles every 200 ms ---- */
        if (imu_ok && (now - last_imu_tick >= IMU_INTERVAL_MS))
        {
            last_imu_tick = now;

            if (BNO055_ReadEuler(&imu) == BNO055_OK) {
                /* Use integer math to avoid float printf issues on some toolchains */
                int h_int = (int)imu.euler.heading;
                int r_int = (int)imu.euler.roll;
                int p_int = (int)imu.euler.pitch;
                int h_dec = (int)((imu.euler.heading - h_int) * 100);
                int r_dec = (int)((imu.euler.roll - r_int) * 100);
                int p_dec = (int)((imu.euler.pitch - p_int) * 100);
                if (h_dec < 0) h_dec = -h_dec;
                if (r_dec < 0) r_dec = -r_dec;
                if (p_dec < 0) p_dec = -p_dec;

                Log_Printf("IMU,%lu,%d.%02d,%d.%02d,%d.%02d\r\n",
                           elapsed,
                           h_int, h_dec,
                           r_int, r_dec,
                           p_int, p_dec);
            }
        }

        /* ---- Status report every 5 seconds ---- */
        if (now - last_stat_tick >= STATUS_INTERVAL_MS)
        {
            last_stat_tick = now;

            Log_Printf("# STATUS: t=%lu PPG=%s IMU=%s PCG=%s\r\n",
                       elapsed,
                       ppg_ok ? "OK" : "FAIL",
                       imu_ok ? "OK" : "FAIL",
                       pcg_ok ? "OK" : "FAIL");

            /* Read IMU calibration status */
            if (imu_ok && BNO055_ReadCalibration(&imu) == BNO055_OK) {
                Log_Printf("# CALIB: sys=%d gyro=%d accel=%d mag=%d\r\n",
                           imu.calib.sys, imu.calib.gyro,
                           imu.calib.accel, imu.calib.mag);
            }
        }

        /* Small delay to prevent tight-loop CPU hogging */
        HAL_Delay(1);
    }
}

/* ================================================================== */
/*  Error handler (required by HAL)                                    */
/* ================================================================== */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);
        for (volatile int i = 0; i < 200000; i++);
    }
}
