/**
 * @file    sim_main.c
 * @brief   Host simulation: superloop vs. FreeRTOS scheduling for the
 *          smart-glasses audio path.
 *
 * Runs on a PC with the FreeRTOS POSIX port. There are no real sensors:
 * each piece of work is modeled by how long it keeps the CPU busy, using
 * the numbers from the firmware.
 *
 *   DMA model      completes one audio half every 50 ms (400 frames @ 8 kHz)
 *                  and bumps block_seq, like the SAI DMA callbacks
 *   audio send     ~17 ms per half (1,604 bytes at 921,600 baud)
 *   PPG read       ~100 ms of command waits (MAX32664 protocol), every 500 ms
 *   IMU read       ~3 ms, every 200 ms
 *
 * Mode "superloop":    one task runs the original main loop (blocking waits).
 * Mode "rtos":         the firmware's task structure: AudioTask highest,
 *                      woken by a notification; PPG/IMU tasks below it, and
 *                      PPG waits sleep (HAL_Delay -> vTaskDelay). The I2C
 *                      mutex is held only during each PPG transfer (~1 ms),
 *                      as in max32664.c with MAX32664_SetBusLock().
 * Mode "rtos-biglock": same, but PpgTask holds the I2C mutex for its whole
 *                      ~100 ms read (the earlier version), to show the effect
 *                      on the IMU period.
 *
 * Reported: audio halves dropped, worst audio latency (half complete ->
 * sent; must stay under 50 ms or the DMA overwrites it), and how late the
 * IMU read starts against its 200 ms schedule.
 *
 * Both modes use the same overrun rule as the firmware: with two halves,
 * if the consumer is more than one block behind block_seq, the older half
 * has been overwritten -> dropped.
 *
 * Usage: ./sim superloop | rtos | rtos-biglock   [seconds, default 10]
 * Set SIM_TRACE=file.csv to log every job interval and DMA event
 * (plot with plot_trace.py).
 */

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HALF_PERIOD_MS   50
#define AUDIO_SEND_MS    17
#define PPG_PERIOD_MS    500
#define PPG_READ_MS      100
#define IMU_PERIOD_MS    200
#define IMU_READ_MS      3
#define I2C_XFER_MS      1   /* one I2C transfer at 100 kHz, a few bytes */

static volatile uint32_t block_seq;
static volatile TickType_t block_tick[2];     /* when each half completed */
static uint32_t sent, dropped, ppg_reads, imu_reads;
static uint32_t audio_lat_max, imu_late_max, imu_late_sum;
static TaskHandle_t audio_task;
static SemaphoreHandle_t i2c_lock;
static int rtos_mode, big_lock;
static uint32_t run_seconds = 10;

/* Optional event trace: kind,t_start_ms,t_end_ms,label */
static FILE *trace;
static void trace_ev(const char *kind, TickType_t t0, TickType_t t1, unsigned v)
{
    if (trace) fprintf(trace, "%s,%u,%u,%u\n", kind, (unsigned)t0, (unsigned)t1, v);
}

/* Keep the CPU busy for ms milliseconds (models polling I/O or a busy wait) */
static void busy_ms(uint32_t ms)
{
    TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(ms)) {
    }
}

/* Same overrun rule as AudioTask in firmware/src/main.c */
static void consume(uint32_t *done)
{
    uint32_t seq = block_seq;
    if (seq - *done > 1U) {
        for (uint32_t b = *done; b < seq - 1U; b++) trace_ev("drop", xTaskGetTickCount(), xTaskGetTickCount(), b);
        dropped += seq - *done - 1U;
        *done = seq - 1U;
    }
    while (*done != seq) {
        TickType_t ready = block_tick[*done & 1U];
        TickType_t t0 = xTaskGetTickCount();
        (*done)++;
        busy_ms(AUDIO_SEND_MS);      /* blocking UART send of one half */
        trace_ev("audio", t0, xTaskGetTickCount(), *done - 1U);
        sent++;
        uint32_t lat = xTaskGetTickCount() - ready;
        if (lat > audio_lat_max) audio_lat_max = lat;
    }
}

/* ---- Hardware model: SAI + circular DMA ---- */
static void DmaModel(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(HALF_PERIOD_MS));
        block_tick[block_seq & 1U] = xTaskGetTickCount();
        trace_ev("dma", block_tick[block_seq & 1U], block_tick[block_seq & 1U], block_seq);
        block_seq++;                              /* HAL_SAI_Rx(Half)CpltCallback */
        if (rtos_mode && audio_task) {
            xTaskNotifyGive(audio_task);          /* vTaskNotifyGiveFromISR on target */
        }
    }
}

/* ---- Superloop: the original main.c structure ---- */
static void SuperLoop(void *arg)
{
    (void)arg;
    uint32_t done = 0;
    TickType_t last_ppg = 0, last_imu = 0;
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        if (block_seq != done) consume(&done);
        if (now - last_ppg >= pdMS_TO_TICKS(PPG_PERIOD_MS)) {
            TickType_t p0 = xTaskGetTickCount();
            last_ppg = now; busy_ms(PPG_READ_MS); ppg_reads++;   /* HAL_Delay busy-waits */
            trace_ev("ppg", p0, xTaskGetTickCount(), 1);
        }
        if (now - last_imu >= pdMS_TO_TICKS(IMU_PERIOD_MS)) {
            uint32_t late = (now - last_imu) - IMU_PERIOD_MS;
            if (imu_reads > 0) {
                imu_late_sum += late;
                if (late > imu_late_max) imu_late_max = late;
            }
            TickType_t i0 = xTaskGetTickCount();
            last_imu = now; busy_ms(IMU_READ_MS); imu_reads++;
            trace_ev("imu", i0, xTaskGetTickCount(), late);
        }
        busy_ms(1);                                              /* HAL_Delay(1) */
    }
}

/* ---- RTOS: the freertos-branch task structure ---- */
static void AudioTask(void *arg)
{
    (void)arg;
    uint32_t done = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        consume(&done);
    }
}

static void PpgTask(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PPG_PERIOD_MS));
        /* MAX32664 read: write, wait, read, twice. 4 x 20 ms gaps + 2 x 10 ms
         * processing waits, all sleeping. Each transfer is ~1 ms on I2C. */
        TickType_t p0 = xTaskGetTickCount();
        if (big_lock) xSemaphoreTake(i2c_lock, portMAX_DELAY);   /* old: whole read */
        for (int i = 0; i < 4; i++) {
            vTaskDelay(pdMS_TO_TICKS(20));                          /* I2C_CMD_GAP_MS */
            if (!big_lock) xSemaphoreTake(i2c_lock, portMAX_DELAY);  /* new: per transfer */
            TickType_t x0 = xTaskGetTickCount();
            busy_ms(I2C_XFER_MS);
            trace_ev("i2c", x0, xTaskGetTickCount(), 0);
            if (!big_lock) xSemaphoreGive(i2c_lock);
            if (i == 0 || i == 2) vTaskDelay(pdMS_TO_TICKS(10));    /* hub processing */
        }
        if (big_lock) xSemaphoreGive(i2c_lock);
        trace_ev("ppg", p0, xTaskGetTickCount(), 0);
        ppg_reads++;
    }
}

static void ImuTask(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_PERIOD_MS));
        xSemaphoreTake(i2c_lock, portMAX_DELAY);
        uint32_t late = xTaskGetTickCount() - last;   /* last = scheduled start */
        TickType_t i0 = xTaskGetTickCount();
        busy_ms(IMU_READ_MS);
        trace_ev("imu", i0, xTaskGetTickCount(), late);
        xSemaphoreGive(i2c_lock);
        imu_late_sum += late;
        if (late > imu_late_max) imu_late_max = late;
        imu_reads++;
    }
}

/* ---- Report and stop ---- */
static void Reporter(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(run_seconds * 1000U));
    if (trace) fflush(trace);
    uint32_t blocks = block_seq;
    printf("\nmode=%s  run=%us\n",
           !rtos_mode ? "superloop" : (big_lock ? "rtos-biglock" : "rtos"), (unsigned)run_seconds);
    printf("  audio halves completed by DMA : %u\n", (unsigned)blocks);
    printf("  audio halves sent             : %u\n", (unsigned)sent);
    printf("  audio halves dropped (overrun): %u  (%.1f%%)\n",
           (unsigned)dropped, blocks ? 100.0 * dropped / blocks : 0.0);
    printf("  worst latency of sent halves  : %u ms  (deadline %u ms)\n",
           (unsigned)audio_lat_max, (unsigned)HALF_PERIOD_MS);
    printf("  PPG reads: %u   IMU reads: %u\n", (unsigned)ppg_reads, (unsigned)imu_reads);
    printf("  IMU start late vs 200 ms grid : worst %u ms, mean %.1f ms\n",
           (unsigned)imu_late_max, imu_reads ? (double)imu_late_sum / imu_reads : 0.0);
    fflush(stdout);
    exit(0);
}

int main(int argc, char **argv)
{
    if (argc < 2 || (strcmp(argv[1], "rtos") && strcmp(argv[1], "superloop")
                     && strcmp(argv[1], "rtos-biglock"))) {
        fprintf(stderr, "usage: %s superloop|rtos|rtos-biglock [seconds]\n", argv[0]);
        return 1;
    }
    rtos_mode = strcmp(argv[1], "superloop") != 0;
    big_lock  = strcmp(argv[1], "rtos-biglock") == 0;
    const char *tp = getenv("SIM_TRACE");
    if (tp) trace = fopen(tp, "w");
    if (argc > 2) run_seconds = (uint32_t)atoi(argv[2]);

    /* DMA hardware model above every software task */
    xTaskCreate(DmaModel, "dma", configMINIMAL_STACK_SIZE, NULL, 6, NULL);
    xTaskCreate(Reporter, "report", configMINIMAL_STACK_SIZE, NULL, 7, NULL);

    i2c_lock = xSemaphoreCreateMutex();

    if (rtos_mode) {
        xTaskCreate(AudioTask, "audio", configMINIMAL_STACK_SIZE, NULL, 4, &audio_task);
        xTaskCreate(PpgTask,   "ppg",   configMINIMAL_STACK_SIZE, NULL, 3, NULL);
        xTaskCreate(ImuTask,   "imu",   configMINIMAL_STACK_SIZE, NULL, 2, NULL);
    } else {
        xTaskCreate(SuperLoop, "loop",  configMINIMAL_STACK_SIZE, NULL, 2, NULL);
    }

    vTaskStartScheduler();
    return 0;
}

/* Required by the POSIX port when configUSE_TIMERS / static alloc are off */
void vAssertCalled(const char *file, unsigned long line)
{
    fprintf(stderr, "assert %s:%lu\n", file, line);
    abort();
}
