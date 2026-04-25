#!/usr/bin/env python3
"""
Smart Glasses Sensor Monitor

Real-time display of heart rate and IMU data from the STM32.
Parses CSV-formatted lines:
    HR,<ms>,<bpm>,<spo2>,<confidence>
    IMU,<ms>,<heading>,<roll>,<pitch>
    # comments (status/debug)

Usage:
    python sensor_monitor.py [COM_PORT]
"""

import sys
import csv
import serial
import serial.tools.list_ports
from datetime import datetime

BAUD_RATE = 921600


def find_port():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        desc = (p.description or '').lower()
        if 'stm' in desc or 'stlink' in desc or 'acm' in desc:
            return p.device
    if ports:
        return ports[0].device
    return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    if not port:
        print("No serial port found!")
        sys.exit(1)

    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    hr_file  = f"heart_rate_{ts}.csv"
    imu_file = f"imu_data_{ts}.csv"

    print("=" * 60)
    print("  Smart Glasses Sensor Monitor")
    print(f"  Port: {port}  Baud: {BAUD_RATE}")
    print(f"  HR  CSV: {hr_file}")
    print(f"  IMU CSV: {imu_file}")
    print("  Press Ctrl+C to stop")
    print("=" * 60 + "\n")

    ser = serial.Serial(port, BAUD_RATE, timeout=1)

    f_hr  = open(hr_file, 'w', newline='')
    f_imu = open(imu_file, 'w', newline='')
    w_hr  = csv.writer(f_hr)
    w_imu = csv.writer(f_imu)
    w_hr.writerow(['timestamp_ms', 'heart_rate_bpm', 'spo2_pct', 'confidence'])
    w_imu.writerow(['timestamp_ms', 'heading_deg', 'roll_deg', 'pitch_deg'])

    hr_count  = 0
    imu_count = 0

    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue

            try:
                line = raw.decode('utf-8', errors='ignore').strip()
            except Exception:
                continue

            if not line:
                continue

            # Debug / status lines
            if line.startswith('#'):
                print(f"  {line}")
                continue

            parts = line.split(',')

            if parts[0] == 'HR' and len(parts) >= 5:
                try:
                    t_ms = int(parts[1])
                    hr   = int(parts[2])
                    spo2 = int(parts[3])
                    conf = int(parts[4])
                    w_hr.writerow([t_ms, hr, spo2, conf])
                    hr_count += 1
                    print(f"  [HR]  {hr:3d} BPM | SpO2: {spo2:3d}% | Conf: {conf:3d}%")
                except ValueError:
                    pass

            elif parts[0] == 'IMU' and len(parts) >= 5:
                try:
                    t_ms = parts[1]
                    h    = parts[2]
                    r    = parts[3]
                    p    = parts[4]
                    w_imu.writerow([t_ms, h, r, p])
                    imu_count += 1
                    print(f"  [IMU] H={h:>7s}  R={r:>7s}  P={p:>7s}")
                except (ValueError, IndexError):
                    pass

    except KeyboardInterrupt:
        print(f"\n\nStopped. HR samples: {hr_count}, IMU samples: {imu_count}")
        print(f"Saved: {hr_file}, {imu_file}")
    finally:
        f_hr.close()
        f_imu.close()
        ser.close()


if __name__ == "__main__":
    main()
