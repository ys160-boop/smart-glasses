#!/usr/bin/env python3
"""Plot sim traces as a logic-analyzer style timeline.

Usage:
  SIM_TRACE=superloop.csv ./sim superloop 3
  SIM_TRACE=rtos.csv      ./sim rtos 3
  python3 plot_trace.py superloop.csv rtos.csv -o timeline.png [--from 400 --to 1500]
"""
import argparse, csv, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D

C_DMA, C_AUD, C_PPG, C_I2C, C_IMU, C_DROP = "#1F4E79", "#3A8DDE", "#F5A623", "#B5651D", "#6B7785", "#C0392B"
ROWS = ["DMA half done", "Audio: UART send", "PPG read", "IMU read"]

def load(path):
    ev = []
    with open(path) as f:
        for k, t0, t1, v in csv.reader(f):
            ev.append((k, int(t0), int(t1), int(v)))
    return ev

def draw(ax, ev, title, lo, hi):
    y = {r: len(ROWS) - 1 - i for i, r in enumerate(ROWS)}
    dma_t = {v: t0 for k, t0, _, v in ev if k == "dma"}
    for k, t0, t1, v in ev:
        if t1 < lo or t0 > hi:
            continue
        if k == "dma":
            ax.vlines(t0, y["DMA half done"] - 0.3, y["DMA half done"] + 0.3, color=C_DMA, lw=2)
        elif k == "audio":
            ax.broken_barh([(t0, max(t1 - t0, 1))], (y["Audio: UART send"] - 0.3, 0.6), color=C_AUD)
        elif k == "ppg":
            busy = v == 1  # superloop: busy-wait the whole read
            ax.broken_barh([(t0, t1 - t0)], (y["PPG read"] - 0.3, 0.6),
                           facecolor=C_PPG if busy else "none", edgecolor=C_PPG, lw=1.5,
                           hatch=None if busy else "////")
        elif k == "i2c":
            ax.broken_barh([(t0, max(t1 - t0, 1))], (y["PPG read"] - 0.3, 0.6), color=C_I2C)
        elif k == "imu":
            ax.broken_barh([(t0, max(t1 - t0, 2))], (y["IMU read"] - 0.3, 0.6), color=C_IMU)
    for k, t0, t1, v in ev:
        if k == "drop" and v in dma_t and lo <= dma_t[v] <= hi:
            ax.plot(dma_t[v] + 25, y["Audio: UART send"], marker="x", color=C_DROP, ms=11, mew=3)
    for t in range((lo // 50) * 50, hi + 1, 50):
        ax.axvline(t, color="#E3E8EF", lw=0.6, zorder=0)
    ax.set_yticks([y[r] for r in ROWS]); ax.set_yticklabels(ROWS, fontsize=10)
    ax.set_ylim(-0.7, len(ROWS) - 0.3); ax.set_xlim(lo, hi)
    ax.set_title(title, loc="left", fontsize=12, fontweight="bold", color="#1F2D3D")
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("traces", nargs="+")
    ap.add_argument("-o", "--out", default="timeline.png")
    ap.add_argument("--from", dest="lo", type=int, default=400)
    ap.add_argument("--to", dest="hi", type=int, default=1500)
    ap.add_argument("--titles", nargs="*")
    a = ap.parse_args()
    fig, axes = plt.subplots(len(a.traces), 1, figsize=(13, 2.3 * len(a.traces) + 0.8), sharex=True)
    axes = axes if len(a.traces) > 1 else [axes]
    for i, (ax, p) in enumerate(zip(axes, a.traces)):
        ev = load(p)
        title = a.titles[i] if a.titles else os.path.splitext(os.path.basename(p))[0]
        draw(ax, ev, title, a.lo, a.hi)
    axes[-1].set_xlabel("time (ms)   ·   grid = 50 ms audio deadline", fontsize=10)
    handles = [Line2D([0], [0], color=C_DMA, lw=2, label="DMA half complete (every 50 ms)"),
               Patch(color=C_AUD, label="Audio half sent (~17 ms)"),
               Line2D([0], [0], marker="x", color=C_DROP, lw=0, ms=9, mew=3, label="Half overwritten (lost)"),
               Patch(color=C_PPG, label="PPG read, CPU busy-waiting"),
               Patch(facecolor="none", edgecolor=C_PPG, hatch="////", label="PPG read, task sleeping"),
               Patch(color=C_I2C, label="PPG I2C transfer (holds bus)"),
               Patch(color=C_IMU, label="IMU read")]
    fig.legend(handles=handles, loc="lower center", ncol=4, fontsize=9, frameon=False)
    fig.tight_layout(rect=(0, 0.09, 1, 1))
    fig.savefig(a.out, dpi=200)
    print("wrote", a.out)

if __name__ == "__main__":
    main()
