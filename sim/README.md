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

Three modes, all with the firmware's overrun rule (with two halves, if the
consumer is more than one block behind `block_seq`, the older half was
overwritten):

- `superloop`: the original main loop; every wait busy-spins.
- `rtos-biglock`: the FreeRTOS task structure, but `PpgTask` holds the I2C
  mutex for its whole ~100 ms read (the first version of this branch).
- `rtos`: the current branch; the MAX32664 driver holds the I2C mutex only
  during each ~1 ms transfer.

```bash
git clone --depth 1 https://github.com/FreeRTOS/FreeRTOS-Kernel ../../FreeRTOS-Kernel
make run          # or: make FREERTOS_KERNEL=/path/to/FreeRTOS-Kernel run
./sim rtos 60     # one mode, 60 s
```

Result (60 s run each):

| Mode | Audio halves dropped | Worst latency of sent halves (deadline 50 ms) | IMU reads (300 expected) | IMU start late vs 200 ms grid |
|------|------|------|------|------|
| superloop | 238 of 1199 (19.8%) | 20 ms | 240 | worst 100 ms, mean 49 ms |
| rtos-biglock | 0 | 19 ms | 299 | worst 139 ms, mean 45 ms |
| rtos | 0 | 18 ms | 299 | worst 19 ms, mean 17 ms |

- In the superloop, every PPG read busy-waits ~100 ms, which spans two 50 ms
  audio windows, so about one half is lost per read. The latency column only
  covers halves that were sent; the lost ones never are.
- With FreeRTOS the audio task has the highest priority and preempts the PPG
  read, and the PPG waits sleep instead of spinning: nothing is dropped.
- Holding the I2C mutex for the whole PPG read makes the IMU wait up to
  ~140 ms. Locking per transfer brings that to ~19 ms, which is the IMU
  waiting behind one 17 ms audio send (the audio task outranks it by design).

### Timeline plot

![Superloop vs FreeRTOS timeline](timeline.png)

```bash
for m in superloop rtos-biglock rtos; do SIM_TRACE=$m.csv ./sim $m 3; done
python3 plot_trace.py superloop.csv rtos-biglock.csv rtos.csv -o timeline.png   # needs matplotlib
```

`SIM_TRACE` makes the sim log every job interval and DMA event as CSV;
`plot_trace.py` draws them like a logic analyzer (400 to 1500 ms window by
default). Red X = a half that was overwritten before it was sent.

This validates the scheduling design only; it does not replace a run on the
STM32H755 board.
