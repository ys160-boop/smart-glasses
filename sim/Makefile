# Host simulation of the audio scheduling (FreeRTOS POSIX port).
# FREERTOS_KERNEL = path to a clone of https://github.com/FreeRTOS/FreeRTOS-Kernel
FREERTOS_KERNEL ?= ../../FreeRTOS-Kernel
PORT = $(FREERTOS_KERNEL)/portable/ThirdParty/GCC/Posix

SRCS = sim_main.c \
       $(FREERTOS_KERNEL)/tasks.c $(FREERTOS_KERNEL)/queue.c $(FREERTOS_KERNEL)/list.c \
       $(FREERTOS_KERNEL)/timers.c $(FREERTOS_KERNEL)/portable/MemMang/heap_3.c \
       $(PORT)/port.c $(PORT)/utils/wait_for_event.c

CFLAGS = -O2 -Wall -I. -I$(FREERTOS_KERNEL)/include -I$(PORT) -I$(PORT)/utils

sim: $(SRCS) FreeRTOSConfig.h
	$(CC) $(CFLAGS) $(SRCS) -o $@ -lpthread

run: sim
	./sim superloop 10
	./sim rtos-biglock 10
	./sim rtos 10

clean:
	rm -f sim
