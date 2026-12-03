/**
 * @file    pcm1808.h
 * @brief   PCM1808 24-bit audio ADC driver for heart sound (PCG) capture
 *
 * Captures audio from CM-01B contact microphone via the PCM1808
 * ADC over SAI/I2S interface with DMA double-buffering.
 *
 * Hardware connections (STM32H755ZI Nucleo-144):
 *   PCM1808 SCK  -> PE5  (SAI1_SCK_A)
 *   PCM1808 LRC  -> PE4  (SAI1_FS_A)
 *   PCM1808 OUT  -> PB2  (SAI1_SD_A)   *** NOT PE6 ***
 *   PCM1808 MCLK <- PE2  (SAI1_MCLK_A, master clock output)
 *   PCM1808 MDO  -> GND  (slave mode)
 *   PCM1808 MDI  -> GND  (slave mode)
 *   PCM1808 FMY  -> GND  (I2S format)
 *   PCM1808 +5V  -> 5V   (analog supply)
 *   PCM1808 3.3  -> 3.3V (digital supply)
 *   CM-01B  RED  -> 3.3V
 *   CM-01B  BLK  -> GND
 *   CM-01B  WHT  -> PCM1808 RIN (right analog input)
 *
 * UART output protocol (binary, 921600 baud):
 *   [0xAA] [0x55] [len_lo] [len_hi] [int32 x N]
 *   len = number of frames (left channel samples)
 *
 * @note    SAI data pin is PB2 (AF6), verified by hardware testing.
 *          PE6 does NOT work for SD_A on STM32H755ZI.
 * @note    DMA buffer must be placed in D2 SRAM (0x30000000)
 *          with MPU set to non-cacheable for DMA coherency.
 */

#ifndef PCM1808_H
#define PCM1808_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

/* ---------------- Buffer configuration ---------------- */

/**
 * Sample rate in Hz. PCM1808 supports up to 96kHz,
 * but 8kHz is sufficient for heart sounds (20-500 Hz).
 */
#define PCM1808_SAMPLE_RATE     8000

/**
 * Frames per half-buffer. At 8kHz this gives 50ms per half.
 * Total DMA buffer = 2 * FRAMES * 2 (stereo) = 1600 words.
 */
#define PCM1808_BUFFER_FRAMES   400

/** Total int32 words in one half-buffer (stereo: L + R) */
#define PCM1808_HALF_WORDS      (PCM1808_BUFFER_FRAMES * 2)

/** Total int32 words in the full double-buffer */
#define PCM1808_BUFFER_WORDS    (PCM1808_HALF_WORDS * 2)

/* ---------------- LED indicator (optional) ---------------- */

#define PCM1808_LED_PORT        GPIOB
#define PCM1808_LED_PIN         GPIO_PIN_0

/* ---------------- Error codes ---------------- */

#define PCM1808_OK              0
#define PCM1808_ERR_SAI_INIT    1   /**< SAI peripheral init failed   */
#define PCM1808_ERR_DMA_START   2   /**< DMA start failed             */
#define PCM1808_ERR_CLOCK       3   /**< PLL2/clock configuration err */
#define PCM1808_ERR_UART        4   /**< UART transmit failed/timed out */

/* ---------------- Data structures ---------------- */

/**
 * @brief Callback function type for new audio data
 *
 * Called from ISR context (half/full DMA complete).
 * The buffer pointer is valid only during the callback;
 * copy or process data before returning.
 *
 * @param samples   Pointer to left-channel int32 samples (24-bit, sign-extended)
 * @param count     Number of samples in this batch (= PCM1808_BUFFER_FRAMES)
 */
typedef void (*PCM1808_DataCallback_t)(const int32_t *samples, uint16_t count);

/**
 * @brief Driver handle
 */
typedef struct {
    SAI_HandleTypeDef   hsai;       /**< SAI peripheral handle         */
    DMA_HandleTypeDef   hdma;       /**< DMA handle for SAI RX         */
    UART_HandleTypeDef *huart;      /**< UART for binary data output   */
    PCM1808_DataCallback_t callback; /**< Optional user callback        */
    volatile uint32_t   block_seq;  /**< Completed halves since Start (ISR increments) */
    volatile uint32_t   block_tick[2]; /**< Tick when each half completed (timestamp) */
    uint8_t             running;    /**< 1 if DMA is active             */
} PCM1808_Handle_t;

/* ---------------- Public API ---------------- */

/**
 * @brief  Initialize SAI1 Block A for PCM1808 I2S reception
 *
 * Configures SAI as master receiver, I2S standard protocol,
 * 24-bit data, stereo, 8kHz. Sets up DMA1_Stream2 for
 * circular double-buffered reception.
 *
 * @param  hdev     Pointer to driver handle (caller allocates)
 * @param  huart    Pointer to UART handle for binary output (or NULL)
 * @param  callback Optional data callback (called from ISR, or NULL)
 * @retval PCM1808_OK on success
 *
 * @note   Call MX_DMA_Init() BEFORE this function to enable DMA1 clock.
 */
uint8_t PCM1808_Init(PCM1808_Handle_t *hdev,
                     UART_HandleTypeDef *huart,
                     PCM1808_DataCallback_t callback);

/**
 * @brief  Start DMA reception (circular mode)
 *
 * After this call, every completed half-buffer increments
 * hdev->block_seq and calls PCM1808_BlockReadyFromISR().
 * Completed block k lives in half (k % 2): even = first half,
 * odd = second half. The consumer keeps its own count of
 * processed blocks; if it falls more than one block behind,
 * the older half has already been overwritten (overrun).
 *
 * @param  hdev  Initialized driver handle
 * @retval PCM1808_OK on success
 */
uint8_t PCM1808_Start(PCM1808_Handle_t *hdev);

/**
 * @brief  Stop DMA reception
 * @param  hdev  Driver handle
 */
void PCM1808_Stop(PCM1808_Handle_t *hdev);

/**
 * @brief  Process the first half of the DMA buffer
 *
 * Extracts left-channel samples and sends them over UART
 * using the binary packet protocol, then calls the user
 * callback if registered.
 *
 * @param  hdev  Driver handle
 * @param  buf   Pointer to DMA buffer base (sai_buffer[0])
 * @retval PCM1808_OK if the whole packet was sent, PCM1808_ERR_UART if not
 */
uint8_t PCM1808_ProcessHalf(PCM1808_Handle_t *hdev, const int32_t *buf);

/**
 * @brief  Process the second half of the DMA buffer
 * @param  hdev  Driver handle
 * @param  buf   Pointer to second half (sai_buffer[PCM1808_HALF_WORDS])
 */
uint8_t PCM1808_ProcessFull(PCM1808_Handle_t *hdev, const int32_t *buf);

/**
 * @brief  Get pointer to the DMA buffer (for external access)
 *
 * The buffer is statically allocated in D2 SRAM.
 * Use this to pass to HAL_SAI_Receive_DMA() if needed.
 */
int32_t *PCM1808_GetBuffer(void);

/**
 * @brief  Hook called from the DMA interrupt after each completed half.
 *
 * Weak default does nothing. The application overrides it to wake
 * the audio task (e.g. vTaskNotifyGiveFromISR). Runs in ISR context:
 * keep it short and use only FromISR RTOS calls.
 */
void PCM1808_BlockReadyFromISR(PCM1808_Handle_t *hdev);

#endif /* PCM1808_H */
