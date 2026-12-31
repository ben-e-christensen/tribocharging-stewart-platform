#!/usr/bin/env python3
"""
Dual-probe live monitor: Statiron + AlphaLab through the probe_daq board.
Same layout as the electrometer fly.py, one window with two sliding plots.

    python3 probe_scope.py                   find the board by itself
    python3 probe_scope.py --statiron-raw    if JP1 is set to RAW

Zero:  hold both probes over something grounded and click it. The last second
       is averaged and taken off both channels. Reset undoes it.

Everything is logged to probe_data/probe_run_<time>.csv as it comes in, and the
last few seconds on screen are saved as a PNG next to it on close.
The *_out_v columns are always the untouched probe outputs, Zero only changes
the *_surface_v ones.
"""

import argparse
import csv
import os
import time
from collections import deque
from datetime import datetime

import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Button

from probe_daq import ProbeDAQ

HISTORY_SECONDS = 5             # width of the live scrolling window
Y_PAD_FRAC = 0.1                # headroom above/below the visible data
ZERO_SECONDS = 1.0              # how much data Zero averages
MAX_POINTS = HISTORY_SECONDS * 200

CHANNELS = [
    {"label": "Statiron", "key": "statiron", "color": "teal", "min_span": 20.0},
    {"label": "AlphaLab", "key": "alphalab", "color": "darkorange", "min_span": 100.0},
]


class Scope:
    def __init__(self, daq, out_dir):
        self.daq = daq
        self.t0 = None
        self.x = deque(maxlen=MAX_POINTS)
        for c in CHANNELS:
            c["raw"] = deque(maxlen=MAX_POINTS)     # surface volts before Zero
            c["zero"] = 0.0
            c["clip"] = False

        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.base = os.path.join(out_dir, f"probe_run_{stamp}")
        self.rows = 0
        self.file = open(self.base + ".csv", "w", newline="")
        self.csv = csv.writer(self.file)
        self.csv.writerow(["timestamp", "statiron_out_v", "alphalab_out_v",
                           "statiron_surface_v", "alphalab_surface_v",
                           "statiron_clip", "alphalab_clip"])

        self.fig, self.axes = plt.subplots(len(CHANNELS), 1, sharex=True, figsize=(9, 7))
        self.lines = []
        for ax, c in zip(self.axes, CHANNELS):
            (ln,) = ax.plot([], [], lw=1.5, color=c["color"])
            ax.set_title(c["label"], fontsize=13, loc="left")
            ax.set_ylabel("Surface voltage (V)", fontsize=10)
            ax.set_xlim(0, HISTORY_SECONDS)
            ax.grid(True, linestyle="--", alpha=0.6)
            self.lines.append(ln)
        self.axes[-1].set_xlabel("Time (s)", fontsize=10)
        self.fig.subplots_adjust(left=0.11, right=0.97, top=0.89, bottom=0.14, hspace=0.25)
        self.fig.suptitle("starting...", fontsize=11)

        self.btn_zero = Button(self.fig.add_axes([0.74, 0.02, 0.11, 0.05]), "Zero")
        self.btn_reset = Button(self.fig.add_axes([0.86, 0.02, 0.11, 0.05]), "Reset")
        self.btn_zero.on_clicked(self.zero)
        self.btn_reset.on_clicked(self.reset_zero)

    def zero(self, _event=None):
        if not self.x:
            return
        n = sum(1 for t in self.x if t >= self.x[-1] - ZERO_SECONDS)
        for c in CHANNELS:
            last = list(c["raw"])[-n:]
            c["zero"] = sum(last) / len(last)

    def reset_zero(self, _event=None):
        for c in CHANNELS:
            c["zero"] = 0.0

    def take_new_data(self):
        for f in self.daq.pop_frames():
            if self.t0 is None:
                self.t0 = f.t
            self.x.append(f.t - self.t0)
            for c in CHANNELS:
                c["raw"].append(getattr(f, c["key"] + "_v"))
                c["clip"] = getattr(f, c["key"] + "_clip")
            st, al = CHANNELS
            self.csv.writerow([f"{f.t:.4f}", f"{f.statiron_out:.5f}", f"{f.alphalab_out:.5f}",
                               f"{f.statiron_v - st['zero']:.2f}",
                               f"{f.alphalab_v - al['zero']:.1f}",
                               int(f.statiron_clip), int(f.alphalab_clip)])
            self.rows += 1
        self.file.flush()

    def update(self, _frame):
        self.take_new_data()
        ok = self.daq.connected and self.daq.self_test_ok is not False
        self.fig.suptitle(("Live: " if self.daq.connected else "NO DATA: ") + self.daq.status,
                          fontsize=11, color="black" if ok else "red")
        if not self.x:
            return self.lines

        x = list(self.x)
        left = max(0.0, x[-1] - HISTORY_SECONDS)
        for ax, ln, c in zip(self.axes, self.lines, CHANNELS):
            y = [v - c["zero"] for v in c["raw"]]
            ln.set_data(x, y)
            ax.set_xlim(left, max(HISTORY_SECONDS, x[-1] + 0.2))

            visible = [v for t, v in zip(x, y) if t >= left]
            lo, hi = min(visible), max(visible)
            # don't zoom in on nothing but noise
            pad = max((hi - lo) * Y_PAD_FRAC, (c["min_span"] - (hi - lo)) / 2)
            ax.set_ylim(lo - pad, hi + pad)

            recent = y[-10:]
            text = f"{c['label']}   {sum(recent) / len(recent):+,.0f} V"
            if c["zero"]:
                text += f"   (zeroed by {c['zero']:+,.0f} V)"
            if c["clip"]:
                text += "   OUT OF RANGE / NOT PLUGGED IN?"
            ax.set_title(text, fontsize=13, loc="left", color="red" if c["clip"] else "black")
        return self.lines

    def finish(self):
        self.take_new_data()
        self.file.close()
        if not self.rows:
            os.remove(self.base + ".csv")
            print("No data captured, nothing saved.")
            return
        fig, axes = plt.subplots(len(CHANNELS), 1, sharex=True, figsize=(11, 7))
        for ax, c in zip(axes, CHANNELS):
            ax.plot(list(self.x), [v - c["zero"] for v in c["raw"]], lw=1.0, color=c["color"])
            ax.set_title(c["label"], fontsize=11, loc="left")
            ax.set_ylabel("Surface voltage (V)", fontsize=10)
            ax.grid(True, linestyle="--", alpha=0.6)
        axes[-1].set_xlabel("Time (s)", fontsize=10)
        fig.tight_layout()
        fig.savefig(self.base + ".png", dpi=150)
        print(f"Saved {self.rows} samples to {self.base}.csv, and the plot as .png")


def main():
    ap = argparse.ArgumentParser(description="Live Statiron + AlphaLab plot.")
    ap.add_argument("--port", help="serial port (default: find the board)")
    ap.add_argument("--statiron-raw", action="store_true", help="JP1 is on RAW")
    ap.add_argument("--out", default="probe_data", help="folder for the CSV and PNG")
    args = ap.parse_args()

    daq = ProbeDAQ(args.port, statiron_raw=args.statiron_raw)
    scope = Scope(daq, args.out)
    daq.start_continuous()
    ani = animation.FuncAnimation(scope.fig, scope.update, interval=50,
                                  blit=False, cache_frame_data=False)
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        daq.close()
        scope.finish()
        del ani


if __name__ == "__main__":
    main()
