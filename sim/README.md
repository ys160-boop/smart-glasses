# Scheduling simulation (host, FreeRTOS POSIX port)

Why the firmware moved from a superloop to FreeRTOS, shown by running the
same timing on a PC. No sensors are simulated; each job is modeled by how long
it holds the CPU, using the firmware's numbers:

| Job | Time | Period |
|-----|------|--------|
| DMA completes one audio half | - | 50 ms (400 frames @ 8 kHz) |
| Send one half over UART | ~17 ms | per half |
| MAX32664 PPG read (command waits) | ~100 ms | 500 ms |
| BNO055 IMU read | ~3 ms | 200 ms |

Both modes use the firmware's overrun rule: with two halves, if the consumer
is more than one block behind `block_seq`, the older half was overwritten.

```bash
git clone --depth 1 https://github.com/FreeRTOS/FreeRTOS-Kernel ../../FreeRTOS-Kernel
make run          # or: make FREERTOS_KERNEL=/path/to/FreeRTOS-Kernel run
```

Result (10 s run):

```
mode=superloop  audio halves 199, sent 161, dropped 38 (19.1%)
mode=rtos       audio halves 199, sent 199, dropped 0  (0.0%)
```

In the superloop, every PPG read busy-waits ~100 ms, which spans two 50 ms
audio windows, so about one half is lost per read. With FreeRTOS the audio task
has the highest priority and preempts the PPG read, and the PPG waits sleep
instead of spinning.

This validates the scheduling design only; it does not replace a run on the
STM32H755 board.
