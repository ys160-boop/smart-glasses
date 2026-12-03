# Hardware Wiring Guide

## MCU: STM32H755ZI Nucleo-144 (CM7 core)

## 1. MAX32664 — PPG Heart Rate / SpO2

| MAX32664 Pin | Nucleo Pin | Function        |
|-------------|-----------|-----------------|
| SDA         | PB9       | I2C1 data       |
| SCL         | PB8       | I2C1 clock      |
| RST         | PC1       | Reset (active low) |
| MFIO        | PC0       | Interrupt (optional) |
| VIN         | 3.3V      | Power supply    |
| GND         | GND       | Ground          |

I2C address: 0x55 (7-bit)

## 2. BNO055 — 9-Axis IMU

| BNO055 Pin | Nucleo Pin | Function        |
|-----------|-----------|-----------------|
| SDA       | PB9       | I2C1 data (shared bus) |
| SCL       | PB8       | I2C1 clock (shared bus) |
| RST       | PC1       | Reset           |
| VIN       | 3.3V      | Power supply    |
| GND       | GND       | Ground          |
| PS0       | GND       | I2C mode select (MUST ground) |
| PS1       | GND       | I2C mode select (MUST ground) |

I2C address: 0x28 (7-bit, PS0=PS1=GND)

**Shared reset:** PC1 drives the RST line of both the MAX32664 and the
BNO055. Resetting one resets the other, so `main.c` pulses PC1 once, waits
for the hub's 2 s boot (longer than the BNO055's 650 ms), and then calls
`MAX32664_InitNoReset()` and `BNO055_InitNoReset()`. Never call
`BNO055_Init()` or `MAX32664_Init()` (which reset) after the other device is
configured. If the two RST lines are ever split onto separate pins, update
the `*_RST_PIN` defines and this note.

**WARNING:** PS0 and PS1 must be connected to GND, otherwise the module defaults to UART mode and I2C will not work.

## 3. PCM1808 — 24-bit Audio ADC (PCG Heart Sound)

| PCM1808 Pin | Nucleo Pin | SAI1 Function  |
|------------|-----------|-----------------|
| SCK        | PE5       | SAI1_SCK_A      |
| LRC        | PE4       | SAI1_FS_A       |
| OUT        | PB2       | SAI1_SD_A (data) |
| MCLK (if present) | PE2 | SAI1_MCLK_A  |
| MDO        | GND       | Slave mode      |
| MDI        | GND       | Slave mode      |
| FMY        | GND       | I2S format      |
| +5V        | 5V        | Analog supply   |
| 3.3V       | 3.3V      | Digital supply  |
| GND        | GND       | Ground          |

**WARNING:** The SAI data pin is PB2, NOT PE6. PE6 was verified to not work on STM32H755ZI.

### CM-01B Microphone -> PCM1808

| CM-01B Wire | Connection    |
|------------|---------------|
| RED        | 3.3V          |
| BLACK      | GND           |
| WHITE      | PCM1808 RIN   |

## 4. Debug UART (USART3)

| Function | Nucleo Pin | Baud Rate |
|----------|-----------|-----------|
| TX       | PB10      | 921600    |
| RX       | PB11      | 921600    |

Connected via ST-Link Virtual COM Port (USB).

## 5. LED

| Function | Pin |
|----------|-----|
| Status LED | PB0 |
