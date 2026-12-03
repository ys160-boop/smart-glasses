/**
 * @file    pcm1808.c
 * @brief   PCM1808 24-bit audio ADC driver implementation
 *
 * Verified working configuration (April 2026):
 *   - SAI1 Block A, Master RX, I2S Standard, 24-bit, Stereo
 *   - DMA1_Stream2, circular mode, word-aligned
 *   - GPIO: PE2=MCLK, PE4=FS, PE5=SCK (AF6), PB2=SD_A (AF6)
 *   - PLL2 provides SAI clock (configured in PeriphCommonClock_Config)
 *   - DMA buffer in D2 SRAM (0x30000000), non-cacheable via MPU
 *
 * Key lessons from debugging:
 *   1. SAI data pin is PB2, NOT PE6 (PE6 did not work)
 *   2. DMA uses Stream2 (not Stream0 or Stream1)
 *   3. Do NOT define DMA IRQ handler in both main.c and it.c
 *   4. HSEM dual-core boot sync required in CM7 main.c
 *   5. UART pins are PB10/PB11, not PD8/PD9
 */

#include "pcm1808.h"
#include <string.h>

/* ================================================================== */
/*  DMA buffer — placed in D2 SRAM for DMA coherency                  */
/*  MPU must configure 0x30000000 region as non-cacheable              */
/* ================================================================== */

#if defined(__GNUC__)
__attribute__((section(".RAM_D2"), aligned(4)))
#endif
static int32_t sai_buffer[PCM1808_BUFFER_WORDS];

/* Temporary buffer for extracted left-channel samples */
static int32_t left_channel[PCM1808_BUFFER_FRAMES];

/* SAI client reference count (for MSP init/deinit) */
static uint32_t sai1_client = 0;

/* Global handle pointer for ISR callbacks */
static PCM1808_Handle_t *g_hdev = NULL;

/* ================================================================== */
/*  HAL MSP callbacks (called automatically by HAL_SAI_Init)           */
/* ================================================================== */

void HAL_SAI_MspInit(SAI_HandleTypeDef *hsai)
{
    GPIO_InitTypeDef gpio = {0};

    if (hsai->Instance == SAI1_Block_A)
    {
        if (sai1_client == 0) {
            __HAL_RCC_SAI1_CLK_ENABLE();
        }
        sai1_client++;

        /* GPIO clocks */
        __HAL_RCC_GPIOE_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        /* PE2 = MCLK_A, PE4 = FS_A, PE5 = SCK_A  (AF6) */
        gpio.Pin       = GPIO_PIN_2 | GPIO_PIN_4 | GPIO_PIN_5;
        gpio.Mode      = GPIO_MODE_AF_PP;
        gpio.Pull      = GPIO_NOPULL;
        gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio.Alternate = GPIO_AF6_SAI1;
        HAL_GPIO_Init(GPIOE, &gpio);

        /* PB2 = SD_A (AF6) — VERIFIED: this is the correct data pin */
        gpio.Pin       = GPIO_PIN_2;
        gpio.Alternate = GPIO_AF6_SAI1;
        HAL_GPIO_Init(GPIOB, &gpio);

        /* DMA1_Stream2 for SAI1_A RX */
        if (g_hdev != NULL)
        {
            g_hdev->hdma.Instance                 = DMA1_Stream2;
            g_hdev->hdma.Init.Request             = DMA_REQUEST_SAI1_A;
            g_hdev->hdma.Init.Direction           = DMA_PERIPH_TO_MEMORY;
            g_hdev->hdma.Init.PeriphInc           = DMA_PINC_DISABLE;
            g_hdev->hdma.Init.MemInc              = DMA_MINC_ENABLE;
            g_hdev->hdma.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
            g_hdev->hdma.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
            g_hdev->hdma.Init.Mode                = DMA_CIRCULAR;
            g_hdev->hdma.Init.Priority            = DMA_PRIORITY_HIGH;
            g_hdev->hdma.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

            if (HAL_DMA_Init(&g_hdev->hdma) != HAL_OK) {
                return;  /* Error — will be caught by caller */
            }

            __HAL_LINKDMA(hsai, hdmarx, g_hdev->hdma);

            /* NVIC for DMA1_Stream2.
             * Priority 5 = configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY:
             * the ISR calls a FreeRTOS FromISR API, so it must not be
             * more urgent (numerically lower) than that limit. */
            HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 5, 0);
            HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
        }
    }
}

void HAL_SAI_MspDeInit(SAI_HandleTypeDef *hsai)
{
    if (hsai->Instance == SAI1_Block_A)
    {
        sai1_client--;
        if (sai1_client == 0) {
            __HAL_RCC_SAI1_CLK_DISABLE();
        }

        HAL_GPIO_DeInit(GPIOE, GPIO_PIN_2 | GPIO_PIN_4 | GPIO_PIN_5);
        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_2);

        if (g_hdev != NULL) {
            HAL_DMA_DeInit(&g_hdev->hdma);
        }
    }
}

/* ================================================================== */
/*  DMA interrupt handler — must be defined exactly ONCE               */
/*  If using stm32h7xx_it.c, remove this and add it there instead     */
/* ================================================================== */

void DMA1_Stream2_IRQHandler(void)
{
    if (g_hdev != NULL) {
        HAL_DMA_IRQHandler(&g_hdev->hdma);
    }
}

/* ================================================================== */
/*  SAI DMA callbacks                                                  */
/* ================================================================== */

__attribute__((weak)) void PCM1808_BlockReadyFromISR(PCM1808_Handle_t *hdev)
{
    (void)hdev;
}

/* Both callbacks do the same minimal work: timestamp the half that
 * just completed, bump the sequence counter, wake the consumer. */
static void block_complete(uint32_t half)
{
    g_hdev->block_tick[half] = HAL_GetTick();
    g_hdev->block_seq++;
    PCM1808_BlockReadyFromISR(g_hdev);
}

void HAL_SAI_RxHalfCpltCallback(SAI_HandleTypeDef *hsai)
{
    if (hsai->Instance == SAI1_Block_A && g_hdev != NULL) {
        block_complete(0);
    }
}

void HAL_SAI_RxCpltCallback(SAI_HandleTypeDef *hsai)
{
    if (hsai->Instance == SAI1_Block_A && g_hdev != NULL) {
        block_complete(1);
    }
}

void HAL_SAI_ErrorCallback(SAI_HandleTypeDef *hsai)
{
    (void)hsai;
    /* Optionally log error via uart_log */
}

/* ================================================================== */
/*  Internal: send binary packet over UART                             */
/* ================================================================== */

/**
 * @brief Extract left channel and transmit as binary packet
 *
 * Protocol: [0xAA][0x55][len_lo][len_hi][int32 x N]
 * Stereo buffer layout: [L0][R0][L1][R1]...[Ln][Rn]
 */
static uint8_t send_packet(PCM1808_Handle_t *hdev,
                           const int32_t *stereo_buf,
                           uint16_t num_frames)
{
    /* Extract left channel (even indices) */
    for (uint16_t i = 0; i < num_frames; i++) {
        left_channel[i] = stereo_buf[i * 2U];
    }

    if (hdev->huart != NULL)
    {
        /* Header */
        uint8_t hdr[4] = {
            0xAA, 0x55,
            (uint8_t)(num_frames & 0xFF),
            (uint8_t)((num_frames >> 8) & 0xFF)
        };
        if (HAL_UART_Transmit(hdev->huart, hdr, 4, 100) != HAL_OK) {
            return PCM1808_ERR_UART;
        }

        /* Data: only counts as sent if the whole packet went out */
        if (HAL_UART_Transmit(hdev->huart,
                              (const uint8_t *)left_channel,
                              (uint16_t)(num_frames * 4U), 500) != HAL_OK) {
            return PCM1808_ERR_UART;
        }
    }

    /* Toggle LED as activity indicator */
    HAL_GPIO_TogglePin(PCM1808_LED_PORT, PCM1808_LED_PIN);

    /* User callback */
    if (hdev->callback != NULL) {
        hdev->callback(left_channel, num_frames);
    }
    return PCM1808_OK;
}

/* ================================================================== */
/*  Public API                                                         */
/* ================================================================== */

int32_t *PCM1808_GetBuffer(void)
{
    return sai_buffer;
}

uint8_t PCM1808_Init(PCM1808_Handle_t *hdev,
                     UART_HandleTypeDef *huart,
                     PCM1808_DataCallback_t callback)
{
    /* Store references */
    hdev->huart     = huart;
    hdev->callback  = callback;
    hdev->block_seq = 0;
    hdev->running   = 0;
    g_hdev          = hdev;  /* For ISR access */

    /* Zero the DMA buffer */
    memset(sai_buffer, 0, sizeof(sai_buffer));

    /*
     * Configure SAI1 Block A as Master Receiver
     *
     * Protocol:  I2S Standard
     * Data size: 24-bit
     * Channels:  Stereo (2 slots)
     * Frequency: 8 kHz
     * Clock:     Uses PLL2 (configured externally in PeriphCommonClock_Config)
     */
    hdev->hsai.Instance               = SAI1_Block_A;
    hdev->hsai.Init.AudioMode         = SAI_MODEMASTER_RX;
    hdev->hsai.Init.Synchro           = SAI_ASYNCHRONOUS;
    hdev->hsai.Init.OutputDrive       = SAI_OUTPUTDRIVE_DISABLE;
    hdev->hsai.Init.NoDivider         = SAI_MCK_OVERSAMPLING_DISABLE;
    hdev->hsai.Init.MckOverSampling   = SAI_MCK_OVERSAMPLING_DISABLE;
    hdev->hsai.Init.FIFOThreshold     = SAI_FIFOTHRESHOLD_EMPTY;
    hdev->hsai.Init.AudioFrequency    = SAI_AUDIO_FREQUENCY_8K;
    hdev->hsai.Init.SynchroExt        = SAI_SYNCEXT_DISABLE;
    hdev->hsai.Init.MonoStereoMode    = SAI_STEREOMODE;
    hdev->hsai.Init.CompandingMode    = SAI_NOCOMPANDING;

    if (HAL_SAI_InitProtocol(&hdev->hsai,
                              SAI_I2S_STANDARD,
                              SAI_PROTOCOL_DATASIZE_24BIT,
                              2) != HAL_OK)
    {
        return PCM1808_ERR_SAI_INIT;
    }

    return PCM1808_OK;
}

uint8_t PCM1808_Start(PCM1808_Handle_t *hdev)
{
    hdev->block_seq = 0;

    /*
     * Start circular DMA reception.
     * Size = number of SAI data items (one 32-bit word each for 24-bit
     * data), i.e. exactly the words in the full buffer. HAL passes it
     * straight to the DMA counter, so a larger value would write past
     * sai_buffer. HalfCplt fires at word 800, Cplt at 1600, then wrap.
     */
    if (HAL_SAI_Receive_DMA(&hdev->hsai,
                             (uint8_t *)sai_buffer,
                             PCM1808_BUFFER_WORDS) != HAL_OK)
    {
        return PCM1808_ERR_DMA_START;
    }

    hdev->running = 1;
    return PCM1808_OK;
}

void PCM1808_Stop(PCM1808_Handle_t *hdev)
{
    HAL_SAI_DMAStop(&hdev->hsai);
    hdev->running = 0;
}

uint8_t PCM1808_ProcessHalf(PCM1808_Handle_t *hdev, const int32_t *buf)
{
    return send_packet(hdev, buf, PCM1808_BUFFER_FRAMES);
}

uint8_t PCM1808_ProcessFull(PCM1808_Handle_t *hdev, const int32_t *buf)
{
    return send_packet(hdev, buf, PCM1808_BUFFER_FRAMES);
}
