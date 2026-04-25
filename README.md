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

Only `firmware/src/main.c` is the entry point. Boot sequence:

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
