#!/usr/bin/env python3
"""
PCM1808 SAI/I2S Heart Sound Receiver

Receives binary audio packets from STM32 over serial and produces
a three-panel plot: raw signal, bandpass-filtered, and envelope
with heart rate estimation.

Protocol: 0xAA 0x55 + len(u16 LE) + int32[] (left channel)

Usage:
    python pcg_receiver.py [COM_PORT]
    python pcg_receiver.py COM3
    python pcg_receiver.py /dev/ttyACM0
"""

import sys
import struct
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from scipy.signal import butter, filtfilt, find_peaks
from datetime import datetime

import serial
import serial.tools.list_ports

# ==================== Configuration ====================

SAMPLE_RATE   = 8000      # Hz (must match firmware)
RECORD_SECONDS = 10       # Recording duration
BAUD_RATE     = 921600

BANDPASS_LOW  = 20        # Hz — heart sounds start here
BANDPASS_HIGH = 500       # Hz — heart sounds end here
SOFTWARE_GAIN = 100       # Post-filter amplification


def find_port():
    """Auto-detect STM32 serial port."""
    ports = serial.tools.list_ports.comports()
    for p in ports:
        desc = (p.description or '').lower()
        if 'stm' in desc or 'stlink' in desc or 'acm' in desc:
            return p.device
    if ports:
        return ports[0].device
    return None


def receive_data(port, seconds):
    """Receive binary PCG packets for the given duration."""
    total_target = SAMPLE_RATE * seconds
    samples = []

    ser = serial.Serial(port, BAUD_RATE, timeout=2)
    ser.reset_input_buffer()
    print(f"  Recording {seconds}s from {port}...")

    while len(samples) < total_target:
        # Sync to header 0xAA 0x55
        b = ser.read(1)
        if len(b) == 0:
            continue
        if b[0] != 0xAA:
            continue
        b2 = ser.read(1)
        if len(b2) == 0 or b2[0] != 0x55:
            continue

        # Read frame count (uint16 LE)
        raw_len = ser.read(2)
        if len(raw_len) < 2:
            continue
        num_frames = struct.unpack('<H', raw_len)[0]

        # Read int32 samples
        raw_data = ser.read(num_frames * 4)
        if len(raw_data) < num_frames * 4:
            continue

        for i in range(num_frames):
            val = struct.unpack_from('<i', raw_data, i * 4)[0]
            samples.append(val)

        pct = min(100, len(samples) * 100 // total_target)
        print(f"\r  Received: {len(samples)}/{total_target} ({pct}%)", end='')

    ser.close()
    print(f"\n  Total samples: {len(samples)}")
    return np.array(samples, dtype=np.float64)


def analyze_and_plot(samples):
    """Bandpass filter, compute envelope, estimate heart rate."""
    t = np.arange(len(samples)) / SAMPLE_RATE

    # Bandpass filter
    nyq = SAMPLE_RATE / 2
    b, a = butter(4, [BANDPASS_LOW / nyq, BANDPASS_HIGH / nyq], btype='band')
    filtered = filtfilt(b, a, samples)
    amplified = filtered * SOFTWARE_GAIN

    # Envelope via Hilbert-like approach (rectify + smooth)
    envelope = np.abs(amplified)
    win_size = int(0.05 * SAMPLE_RATE)  # 50 ms window
    kernel = np.ones(win_size) / win_size
    env_smooth = np.convolve(envelope, kernel, mode='same')

    # Plot
    fig, axes = plt.subplots(3, 1, figsize=(14, 8), sharex=True)
    fig.suptitle("PCM1808 PCG Heart Sound Analysis", fontsize=14)

    # 1. Raw signal
    axes[0].plot(t, samples, linewidth=0.4, color='steelblue')
    axes[0].set_title("Raw PCM1808 24-bit samples")
    axes[0].set_ylabel("ADC value")
    axes[0].grid(True, alpha=0.3)

    # 2. Filtered + amplified
    axes[1].plot(t, amplified, linewidth=0.5, color='steelblue')
    axes[1].set_title(f"Bandpass {BANDPASS_LOW}-{BANDPASS_HIGH} Hz + {SOFTWARE_GAIN}x gain")
    axes[1].set_ylabel("Amplitude")
    axes[1].axhline(0, color='gray', linewidth=0.5)
    axes[1].grid(True, alpha=0.3)

    # 3. Envelope with peak detection
    axes[2].plot(t, env_smooth, linewidth=1.2, color='crimson')
    axes[2].set_title("Envelope energy — look for repeating peaks (S1/S2)")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Energy")
    axes[2].grid(True, alpha=0.3)

    threshold = np.mean(env_smooth) + np.std(env_smooth)
    peaks, _ = find_peaks(env_smooth, height=threshold,
                          distance=int(0.3 * SAMPLE_RATE))

    if len(peaks) > 1:
        axes[2].plot(t[peaks], env_smooth[peaks], 'v',
                     color='orange', markersize=8,
                     label=f'Peaks n={len(peaks)}')
        intervals = np.diff(t[peaks])
        valid = intervals[(intervals > 0.3) & (intervals < 1.5)]
        if len(valid) > 0:
            bpm = 60 / np.mean(valid)
            axes[2].legend(title=f'Est. heart rate: {bpm:.0f} BPM', fontsize=11)
            print(f"  Estimated heart rate: {bpm:.0f} BPM")
        else:
            axes[2].legend()
    else:
        axes[2].set_title("Envelope — no clear peaks, try pressing sensor harder")

    plt.tight_layout()

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    img_file = f"pcg_heart_{ts}.png"
    csv_file = f"pcg_filtered_{ts}.csv"

    plt.savefig(img_file, dpi=150)
    np.savetxt(csv_file,
               np.column_stack((t, amplified, env_smooth)),
               delimiter=',',
               header='time_s,filtered_amplified,envelope',
               comments='')

    print(f"  Saved plot: {img_file}")
    print(f"  Saved data: {csv_file}")
    plt.show()


def main():
    print("=" * 50)
    print("  PCG Heart Sound Receiver (PCM1808)")
    print("  Wiring: CM-01B WHITE -> PCM1808 RIN")
    print("=" * 50 + "\n")

    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    if not port:
        print("No serial port found!")
        sys.exit(1)

    print(f"Using port: {port}\n")
    samples = receive_data(port, RECORD_SECONDS)

    if len(samples) > 0:
        analyze_and_plot(samples)
    else:
        print("No data received.")


if __name__ == "__main__":
    main()
