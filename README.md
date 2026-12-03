# Smart Glasses — Multi-Sensor Firmware

Wearable smart glasses prototype capturing physiological signals with three sensor modules on STM32H755ZI (CM7 core only).

## Sensors

| Module | Sensor | Interface | Output |
|--------|--------|-----------|--------|
| `drivers/max32664` | MAX32664 + MAX30101 (PPG) | I2C1 @ 0x55 | Heart rate, SpO2, confidence |
| `drivers/bno055` | BNO055 (9-axis IMU) | I2C1 @ 0x28 | Heading, roll, pitch |
| `drivers/pcm1808` | PCM1808 + CM-01B (PCG) | SAI1 I2S + DMA | 24-bit heart sound @ 8 kHz |

## Project Structure

```
smart-glasses-firmware/
│
├── firmware/                   # STM32 platform layer (CubeMX-generated + custom)
│   ├── src/
│   │   ├── main.c              ← entry point, integrates all sensor modules
│   │   ├── system_config.c     ← clock, MPU, DMA, I2C, UART, GPIO init
│   │   ├── stm32h7xx_hal_msp.c       ← HAL MSP callbacks (I2C, UART pins)
│   │   ├── stm32h7xx_it.c            ← Cortex interrupt handlers (SysTick etc.)
│   │   ├── system_stm32h7xx_dualcore_boot_cm4_cm7.c  ← SystemInit
│   │   ├── syscalls.c / sysmem.c      ← newlib stubs
│   │   └──
│   ├── inc/
│   │   ├── main.h
│   │   ├── system_config.h
│   │   ├── stm32h7xx_hal_conf.h       ← HAL feature toggles
│   │   └── stm32h7xx_it.h
│   ├── startup/
│   │   └── startup_stm32h755zitx.s    ← vector table + Reset_Handler
│   └── STM32H755ZITX_FLASH.ld        ← linker script (includes .RAM_D2)
│
├── drivers/                    # Modular sensor drivers (our code)
│   ├── max32664/
│   │   ├── max32664.h          ← API: Init, ReadSample, GetLatest
│   │   └── max32664.c
│   ├── bno055/
│   │   ├── bno055.h            ← API: Init, ReadEuler, ReadAccel, ReadGyro
│   │   └── bno055.c
│   └── pcm1808/
│       ├── pcm1808.h           ← API: Init, Start, Stop, ProcessHalf/Full
│       └── pcm1808.c           ← includes SAI MSP + DMA IRQ handler
│
├── app/                        # Application-level utilities
│   ├── uart_log.h              ← Log_Print, Log_Printf
│   └── uart_log.c
│
├── python/                     # Host-side data tools
│   ├── pcg_receiver.py         ← heart sound capture + bandpass + BPM estimate
│   └── sensor_monitor.py       ← real-time HR/IMU display + CSV logging
│
├── docs/
│   └── wiring.md               ← complete pin assignments & gotchas
│
├── test_1.ioc                  # STM32CubeMX project file
├── .gitignore
└── README.md
```

### What goes where

| Directory | Who writes it | Purpose |
|-----------|--------------|---------|
| `drivers/` | Us | Reusable sensor drivers, each with clean `.h` API |
| `app/` | Us | Cross-cutting utilities (logging, future: data fusion) |
| `firmware/src/main.c` | Us | Application logic — calls driver APIs |
| `firmware/src/system_config.c` | Us | Hardware init (clock, peripherals) |
| `firmware/` (other files) | CubeMX | Platform plumbing — don't edit unless necessary |

## How It Runs

Only `firmware/src/main.c` is the entry point. The sequence below is the
original bare-metal **superloop** version (branch `main`). The FreeRTOS boot
sequence on branch `freertos` is in the next section.

```
Reset_Handler (startup .s)
  → SystemInit (system_stm32h7xx_dualcore_boot_cm4_cm7.c)
  → main()
      → MPU_Config()           # D2 SRAM non-cacheable for DMA
      → SystemClock_Config()   # HSI 64 MHz
      → PeriphCommonClock_Config()  # PLL2 for SAI
      → MX_GPIO / DMA / UART / I2C init
      → MAX32664_Init()        # PPG sensor
      → BNO055_Init()          # IMU sensor
      → PCM1808_Init() + Start()  # heart sound DMA
      → while(1) { poll sensors, process DMA buffers }
```

## FreeRTOS version (branch `freertos`)

> The first FreeRTOS build of this firmware lived on another machine and was lost.
> This branch rebuilds it (December 2026) from the same design. It compiles and
> links with arm-none-eabi-gcc 13.2, the STM32H7 HAL and the FreeRTOS kernel;
> re-verify on the board before relying on it.

**Why an RTOS:** the heart sound arrives continuously at 8 kHz, far faster than
the PPG (every 500 ms) and IMU (every 200 ms). Each DMA half-buffer (400 frames)
must be handled within 50 ms, but one MAX32664 read spends ~100 ms in command
waits. In the superloop that read could hold the audio past its deadline; with
FreeRTOS the audio task preempts it.

### Tasks (priority by deadline)

| Task | Prio | Trigger | Job |
|------|------|---------|-----|
| `AudioTask` | 4 | DMA half/full ISR -> task notification | Send the completed half; count overruns; skip while wearer is moving |
| `PpgTask` | 3 | every 500 ms | MAX32664 heart rate / SpO2 |
| `ImuTask` | 2 | every 200 ms | BNO055 Euler angles + still/moving from accel change |
| `HealthTask` | 1 | every 5 s | Status, audio counters, stack high-water marks, free heap |

### Boot sequence (FreeRTOS)

```
main()
  → MPU_Config()                 # D2 SRAM non-cacheable for the DMA buffer
  → HAL_Init()                   # HAL tick on TIM6 (SysTick belongs to FreeRTOS)
  → SystemClock_Config() + PeriphCommonClock_Config()   # HSI 64 MHz, PLL2 for SAI
  → MX_GPIO / DMA / UART / I2C init
  → MAX32664_Init(), BNO055_Init()   # single-threaded, before any RTOS object
  → Log_CreateLock(), i2c_lock, state_events
  → xTaskCreate(Audio, Ppg, Imu, Health)   # PPG/IMU only if that sensor is OK
  → PCM1808_Init() + Start()     # audio DMA last: AudioTask must exist first
  → vTaskStartScheduler()
```

### Design notes

- **ISR stays tiny:** the SAI DMA callbacks timestamp the half, increment
  `block_seq`, and call `vTaskNotifyGiveFromISR()`. Nothing else.
- **Overrun detection:** with two halves, if `AudioTask` falls more than one
  block behind `block_seq`, the older half was already overwritten. It is counted
  in `dropped` (printed every 5 s) instead of being silently sent.
- **Interrupt priority:** DMA1_Stream2 is at NVIC priority 5 =
  `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`, the most urgent level allowed to
  call FreeRTOS FromISR APIs.
- **Shared buses:** USART3 is guarded by a mutex (`Log_Lock`), so a text line
  can't land inside a binary audio packet. I2C1 (PPG + IMU) has its own mutex.
  FreeRTOS mutexes use priority inheritance. The MAX32664 driver takes the
  I2C mutex only around each transfer and releases it during its 10-20 ms
  command waits, so a ~100 ms PPG read does not delay the 200 ms IMU read.
- **Counters mean what they say:** `sent` counts only halves whose header and
  data both left the UART; failed sends go to `tx_err`. BNO055 init checks
  every configuration write and reads back NDOF mode before reporting OK.
- **HAL_Delay yields:** `app/rtos_delay.c` overrides the weak `HAL_Delay()` to
  call `vTaskDelay()` once the scheduler runs, so the PPG command waits sleep
  instead of spinning.
- **Motion gating:** `ImuTask` sets `EVT_WEARER_STILL` when the summed accel
  change stays under the threshold for 1 s; `AudioTask` only streams while it
  is set (motion artifacts swamp the 20-500 Hz heart sound).
- **Init order:** sensors are initialized before any RTOS object is created.
  On Cortex-M, a FreeRTOS critical section before the scheduler starts leaves
  kernel-level interrupts (including the TIM6 HAL tick) masked until
  `vTaskStartScheduler()`, so a `HAL_Delay()` after that point would hang.

### CubeMX setup

1. `Middleware > FREERTOS`: enable, interface CMSIS_V2, heap_4, 32 KB heap.
2. `SYS > Timebase Source`: **TIM6** (SysTick is used by FreeRTOS).
3. `NVIC`: DMA1 Stream2 preemption priority **5**.
4. Use `firmware/inc/FreeRTOSConfig.h` and `firmware/src/stm32h7xx_hal_timebase_tim.c`
   from this branch, and add `app/rtos_delay.c` to the build.

Python tools are unchanged: the UART protocol is the same.

### Scheduling simulation

`sim/` runs the superloop and the RTOS task structure on a PC with the FreeRTOS
POSIX port, using the firmware's timings. Superloop: ~19% of audio halves
overwritten; FreeRTOS: 0. See [`sim/README.md`](sim/README.md). This is a
scheduling model on a PC, not a board measurement: re-check `dropped` and
`tx_err` in the `# AUDIO` status line on hardware.

## Building (STM32CubeIDE)

1. Open `test_1.ioc` in CubeIDE — this gives you the HAL/CMSIS libraries
2. Add source folders to the CM7 build configuration:
   - `firmware/src`, `drivers/max32664`, `drivers/bno055`, `drivers/pcm1808`, `app`
3. Add include paths:
   - `firmware/inc`, `drivers/max32664`, `drivers/bno055`, `drivers/pcm1808`, `app`
4. Use `firmware/STM32H755ZITX_FLASH.ld` as the linker script
5. Build and flash (CM7 target)

## UART Output (921600 baud)

```
# Status/debug lines
HR,<ms>,<bpm>,<spo2>,<confidence>        # every 500 ms
IMU,<ms>,<heading>,<roll>,<pitch>        # every 200 ms
<0xAA><0x55><len_lo><len_hi><int32[]>    # PCG binary audio (continuous)
```

## Python Tools

```bash
pip install pyserial matplotlib scipy numpy

python python/pcg_receiver.py COM3       # record + analyze heart sounds
python python/sensor_monitor.py COM3     # real-time HR/IMU monitor
```

## Hardware Wiring

See [`docs/wiring.md`](docs/wiring.md) for full pin table. Key gotchas:

- **SAI data pin is PB2, NOT PE6** (verified by hardware testing)
- **BNO055 PS0 and PS1 must be grounded** (otherwise defaults to UART mode)
- **UART is PB10/PB11**, not PD8/PD9

## Author

Yiming Sun — Rice University ECE (ys160@rice.edu)
