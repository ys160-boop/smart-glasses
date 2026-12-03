/**
 * @file    main.c
 * @brief   Smart Glasses Multi-Sensor Firmware, FreeRTOS version (STM32H755ZI CM7)
 *
 * Sensors:
 *   1. PCM1808  - 24-bit PCG heart sound via SAI1/I2S + circular DMA (8 kHz)
 *   2. MAX32664 - PPG heart rate / SpO2 via I2C1 (sensor hub, slow commands)
 *   3. BNO055   - 9-axis IMU via I2C1 (motion gating + orientation)
 *
 * Why an RTOS: the heart sound arrives continuously at 8 kHz, far faster
 * than the other two signals, and each DMA half-buffer (400 frames) must be
 * handled within 50 ms. The PPG sensor hub needs ~100 ms of command waits
 * per read. In a superloop that read can hold up the audio past its
 * deadline; with FreeRTOS the audio task preempts it.
 *
 * Tasks (priority high -> low, chosen by deadline):
 *   AudioTask   prio 4  woken by DMA ISR; sends each half (deadline 50 ms)
 *   PpgTask     prio 3  heart rate / SpO2 every 500 ms
 *   ImuTask     prio 2  orientation + still/moving detection every 200 ms
 *   HealthTask  prio 1  status, drop counters, stack/heap usage every 5 s
 *
 * Shared resources:
 *   USART3  - Log_Lock()/Log_Unlock() mutex (uart_log.c)
 *   I2C1    - i2c_lock mutex (PPG and IMU share the bus)
 *
 * UART output (921600 baud), unchanged from the superloop version so the
 * Python tools still work:
 *   HR,<ms>,<bpm>,<spo2>,<confidence>
 *   IMU,<ms>,<heading>,<roll>,<pitch>
 *   PCG binary packets: 0xAA 0x55 + len + int32[]
 *
 * Project setup (STM32CubeMX): Middleware > FREERTOS enabled (CMSIS_V2
 * interface), SYS > Timebase Source = TIM6 (SysTick belongs to FreeRTOS).
 * See README "FreeRTOS version".
 */

#include "stm32h7xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "event_groups.h"

#include "main.h"
#include "system_config.h"
#include "max32664.h"
#include "bno055.h"
#include "pcm1808.h"
#include "uart_log.h"

#include <math.h>
#include <stdlib.h>

/* ================================================================== */
/*  Configuration                                                      */
/* ================================================================== */

#define PPG_PERIOD_MS        500
#define IMU_PERIOD_MS        200
#define HEALTH_PERIOD_MS     5000

/* Motion detection: sum of |delta accel| on x/y/z between two IMU reads.
 * Threshold picked empirically from still vs. moving recordings. */
#define MOTION_THRESHOLD_MS2 0.6f
/* Stay "moving" this long after the last motion, so the gate doesn't
 * chatter on every small head movement. */
#define MOTION_HOLD_MS       1000

#define PRIO_AUDIO   (tskIDLE_PRIORITY + 4)
#define PRIO_PPG     (tskIDLE_PRIORITY + 3)
#define PRIO_IMU     (tskIDLE_PRIORITY + 2)
#define PRIO_HEALTH  (tskIDLE_PRIORITY + 1)

/* Stack sizes in words (4 bytes). Log_Printf puts a 256-byte buffer
 * on the caller's stack, so every task that logs needs headroom. */
#define STACK_AUDIO   512
#define STACK_PPG     512
#define STACK_IMU     512
#define STACK_HEALTH  640

#define EVT_WEARER_STILL  (1U << 0)

/* ================================================================== */
/*  Sensor handles and shared state                                    */
/* ================================================================== */

static MAX32664_Handle_t ppg;
static BNO055_Handle_t   imu;
static PCM1808_Handle_t  pcg;

static uint8_t ppg_ok, imu_ok, pcg_ok;

static TaskHandle_t       audio_task;
static TaskHandle_t       ppg_task, imu_task, health_task;
static SemaphoreHandle_t  i2c_lock;
static EventGroupHandle_t state_events;

/* Audio statistics (written by AudioTask, read by HealthTask) */
static volatile uint32_t audio_sent;      /* halves sent to the PC        */
static volatile uint32_t audio_gated;     /* halves skipped while moving  */
static volatile uint32_t audio_dropped;   /* halves overwritten (overrun) */
static volatile uint32_t audio_tx_err;    /* halves whose UART send failed */

static uint32_t boot_tick;

/* Shared I2C1 bus lock, handed to the MAX32664 driver */
static void i2c_bus_lock(void)   { xSemaphoreTake(i2c_lock, portMAX_DELAY); }
static void i2c_bus_unlock(void) { xSemaphoreGive(i2c_lock); }

/* ================================================================== */
/*  ISR -> AudioTask                                                   */
/* ================================================================== */

/* Called from the DMA interrupt after every completed half (pcm1808.c).
 * Only a notification: all real work happens in AudioTask. */
void PCM1808_BlockReadyFromISR(PCM1808_Handle_t *hdev)
{
    (void)hdev;
    BaseType_t woken = pdFALSE;
    if (audio_task != NULL) {
        vTaskNotifyGiveFromISR(audio_task, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

/* ================================================================== */
/*  Tasks                                                              */
/* ================================================================== */

/**
 * AudioTask: highest priority. Blocks until the DMA ISR reports a
 * completed half, then sends it. block_seq counts completed halves;
 * `done` counts halves this task has consumed. With only two halves,
 * if the task falls more than one block behind, the older half has
 * already been overwritten by the DMA: count it as dropped and skip
 * to the newest complete half.
 */
static void AudioTask(void *arg)
{
    (void)arg;
    int32_t *buf  = PCM1808_GetBuffer();
    uint32_t done = 0;

    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint32_t seq = pcg.block_seq;          /* snapshot (32-bit read is atomic) */

        if (seq - done > 1U) {
            audio_dropped += (seq - done - 1U);
            done = seq - 1U;
        }

        while (done != seq)
        {
            uint32_t half = done & 1U;          /* even block = first half */
            done++;

            /* Motion gating: only stream heart sound while the wearer is
             * still; motion artifacts swamp the 20-500 Hz heart sounds. */
            if ((xEventGroupGetBits(state_events) & EVT_WEARER_STILL) == 0U) {
                audio_gated++;
                continue;
            }

            Log_Lock();                          /* whole packet, no interleaving */
            uint8_t ret = (half == 0U)
                        ? PCM1808_ProcessHalf(&pcg, &buf[0])
                        : PCM1808_ProcessFull(&pcg, &buf[PCM1808_HALF_WORDS]);
            Log_Unlock();

            /* "sent" means the whole packet left the UART, not just tried */
            if (ret == PCM1808_OK) {
                audio_sent++;
            } else {
                audio_tx_err++;
            }
        }
    }
}

/** PpgTask: heart rate / SpO2 every 500 ms. The read takes ~100 ms of
 *  command waits, which now sleep (rtos_delay.c) instead of spinning.
 *  The driver takes i2c_lock only around each I2C transfer (a few ms) and
 *  releases it during the waits, so ImuTask keeps its 200 ms period. */
static void PpgTask(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PPG_PERIOD_MS));

        uint8_t ret = MAX32664_ReadSample(&ppg);   /* locks per transfer */

        if (ret == MAX32664_OK) {
            const MAX32664_Data_t *d = MAX32664_GetLatest(&ppg);
            Log_Printf("HR,%lu,%d,%d,%d\r\n",
                       (unsigned long)(HAL_GetTick() - boot_tick),
                       d->heart_rate, d->spo2, d->confidence);
        }
    }
}

/** ImuTask: orientation every 200 ms, and still/moving classification
 *  from the change in acceleration between reads. */
static void ImuTask(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    BNO055_Vector_t prev = {0};
    uint8_t  have_prev = 0;
    uint32_t last_motion_tick = 0;

    for (;;)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_PERIOD_MS));

        xSemaphoreTake(i2c_lock, portMAX_DELAY);
        uint8_t ret_e = BNO055_ReadEuler(&imu);
        uint8_t ret_a = BNO055_ReadAccel(&imu);
        xSemaphoreGive(i2c_lock);

        uint32_t now = HAL_GetTick();

        if (ret_a == BNO055_OK) {
            if (have_prev) {
                float delta = fabsf(imu.accel.x - prev.x)
                            + fabsf(imu.accel.y - prev.y)
                            + fabsf(imu.accel.z - prev.z);
                if (delta > MOTION_THRESHOLD_MS2) {
                    last_motion_tick = now;
                }
            }
            prev = imu.accel;
            have_prev = 1;

            if (now - last_motion_tick >= MOTION_HOLD_MS) {
                xEventGroupSetBits(state_events, EVT_WEARER_STILL);
            } else {
                xEventGroupClearBits(state_events, EVT_WEARER_STILL);
            }
        }

        if (ret_e == BNO055_OK) {
            /* Integer formatting: avoids float printf support on newlib-nano */
            int h_int = (int)imu.euler.heading;
            int r_int = (int)imu.euler.roll;
            int p_int = (int)imu.euler.pitch;
            int h_dec = abs((int)((imu.euler.heading - h_int) * 100));
            int r_dec = abs((int)((imu.euler.roll    - r_int) * 100));
            int p_dec = abs((int)((imu.euler.pitch   - p_int) * 100));

            Log_Printf("IMU,%lu,%d.%02d,%d.%02d,%d.%02d\r\n",
                       (unsigned long)(now - boot_tick),
                       h_int, h_dec, r_int, r_dec, p_int, p_dec);
        }
    }
}

/** HealthTask: lowest priority. Reports sensor status, audio counters,
 *  stack high-water marks and free heap, so problems show up in the log
 *  instead of being guessed. */
static void HealthTask(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(HEALTH_PERIOD_MS));

        Log_Printf("# STATUS: t=%lu PPG=%s IMU=%s PCG=%s still=%d\r\n",
                   (unsigned long)(HAL_GetTick() - boot_tick),
                   ppg_ok ? "OK" : "FAIL",
                   imu_ok ? "OK" : "FAIL",
                   pcg_ok ? "OK" : "FAIL",
                   (xEventGroupGetBits(state_events) & EVT_WEARER_STILL) ? 1 : 0);

        Log_Printf("# AUDIO: blocks=%lu sent=%lu gated=%lu dropped=%lu tx_err=%lu\r\n",
                   (unsigned long)pcg.block_seq,
                   (unsigned long)audio_sent,
                   (unsigned long)audio_gated,
                   (unsigned long)audio_dropped,
                   (unsigned long)audio_tx_err);

        Log_Printf("# STACK free (words): audio=%lu ppg=%lu imu=%lu health=%lu heap=%lu\r\n",
                   (unsigned long)uxTaskGetStackHighWaterMark(audio_task),
                   (unsigned long)(ppg_task ? uxTaskGetStackHighWaterMark(ppg_task) : 0),
                   (unsigned long)(imu_task ? uxTaskGetStackHighWaterMark(imu_task) : 0),
                   (unsigned long)uxTaskGetStackHighWaterMark(NULL),
                   (unsigned long)xPortGetFreeHeapSize());

        if (imu_ok) {
            xSemaphoreTake(i2c_lock, portMAX_DELAY);
            uint8_t ret = BNO055_ReadCalibration(&imu);
            xSemaphoreGive(i2c_lock);
            if (ret == BNO055_OK) {
                Log_Printf("# CALIB: sys=%d gyro=%d accel=%d mag=%d\r\n",
                           imu.calib.sys, imu.calib.gyro,
                           imu.calib.accel, imu.calib.mag);
            }
        }
    }
}

/* ================================================================== */
/*  Main                                                               */
/* ================================================================== */

int main(void)
{
    /* ---- Low-level init (MPU first: DMA buffer region non-cacheable) ---- */
    MPU_Config();
    HAL_Init();                 /* HAL timebase = TIM6 (see hal_timebase_tim.c) */
    SystemClock_Config();
    PeriphCommonClock_Config();

    /* ---- Peripherals (order matters: DMA before SAI) ---- */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART3_UART_Init();
    MX_I2C1_Init();

    Log_Init(&huart3);
    Log_Print("\r\n# =============================================\r\n");
    Log_Print("#  Smart Glasses Multi-Sensor Firmware (FreeRTOS)\r\n");
    Log_Print("#  MCU: STM32H755ZI (CM7 @ 64 MHz HSI)\r\n");
    Log_Print("# =============================================\r\n");

    /* ---- Sensor init: single-threaded, before the scheduler ----
     * PC1 drives RST of BOTH the MAX32664 and the BNO055 (docs/wiring.md).
     * Pulse it once, wait for the slower device (hub: 2 s, BNO055: 650 ms),
     * then configure both. Calling each driver's own reset would let the
     * BNO055 reset undo the MAX32664 configuration while ppg_ok stays 1. */
    MAX32664_Reset(&ppg);                       /* shared PC1 pulse + 2 s */
    if (MAX32664_InitNoReset(&ppg, &hi2c1) == MAX32664_OK) {
        ppg_ok = 1;
    } else {
        Log_Printf("# [PPG] MAX32664 FAILED (err=0x%02X)\r\n", ppg.last_error);
    }

    uint8_t imu_ret = BNO055_InitNoReset(&imu, &hi2c1);   /* no 2nd reset */
    if (imu_ret == BNO055_OK) {
        imu_ok = 1;
    } else {
        Log_Printf("# [IMU] BNO055 FAILED (err=%d)\r\n", imu_ret);
    }

    /* ---- RTOS objects ----
     * Created only AFTER sensor init, on purpose: on Cortex-M, the first
     * FreeRTOS critical section before the scheduler starts leaves
     * interrupts at or below configMAX_SYSCALL_INTERRUPT_PRIORITY masked
     * until vTaskStartScheduler(). That includes the TIM6 HAL tick, so a
     * HAL_Delay() in sensor init after this point would wait forever. */
    Log_CreateLock();
    i2c_lock     = xSemaphoreCreateMutex();
    state_events = xEventGroupCreate();
    configASSERT(i2c_lock != NULL && state_events != NULL);
    MAX32664_SetBusLock(&ppg, i2c_bus_lock, i2c_bus_unlock);

    /* No IMU means no motion information: let audio stream ungated. */
    if (!imu_ok) {
        xEventGroupSetBits(state_events, EVT_WEARER_STILL);
    }

    /* ---- Tasks ---- */
    BaseType_t ok = pdPASS;
    ok &= xTaskCreate(AudioTask,  "audio",  STACK_AUDIO,  NULL, PRIO_AUDIO,  &audio_task);
    if (ppg_ok) ok &= xTaskCreate(PpgTask, "ppg", STACK_PPG, NULL, PRIO_PPG, &ppg_task);
    if (imu_ok) ok &= xTaskCreate(ImuTask, "imu", STACK_IMU, NULL, PRIO_IMU, &imu_task);
    ok &= xTaskCreate(HealthTask, "health", STACK_HEALTH, NULL, PRIO_HEALTH, &health_task);
    configASSERT(ok == pdPASS);

    /* Start audio last: the audio task must exist before the first DMA
     * interrupt notifies it. Until the scheduler starts, that interrupt
     * stays pending (masked), then runs immediately. */
    if (PCM1808_Init(&pcg, &huart3, NULL) == PCM1808_OK &&
        PCM1808_Start(&pcg) == PCM1808_OK) {
        pcg_ok = 1;
    } else {
        Log_Print("# [PCG] SAI/DMA start FAILED\r\n");
    }

    Log_Printf("# Sensors: PPG=%s  IMU=%s  PCG=%s\r\n",
               ppg_ok ? "OK" : "FAIL",
               imu_ok ? "OK" : "FAIL",
               pcg_ok ? "OK" : "FAIL");
    Log_Print("# Starting scheduler...\r\n");

    boot_tick = HAL_GetTick();
    vTaskStartScheduler();

    /* Only reached if there was not enough heap for the idle/timer tasks */
    Error_Handler();
}

/* ================================================================== */
/*  FreeRTOS hooks                                                     */
/* ================================================================== */

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    Error_Handler();
}

void vApplicationMallocFailedHook(void)
{
    Error_Handler();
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
