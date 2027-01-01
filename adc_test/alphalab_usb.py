#!/usr/bin/env python3
"""
Read the AlphaLab USSVM2 over its USB port, no AlphaApp needed.

    python3 alphalab_usb.py                     print readings
    python3 alphalab_usb.py --log               same, and save them to a CSV
    python3 alphalab_usb.py --fit USB.csv ADC.csv
                                                calibrate the analog output from a --log
                                                file and a probe_scope.py file recorded
                                                at the same time
    python3 alphalab_usb.py --cal               both on one PC, if grounding allows it

Plugging the meter's USB and its analog output into the same PC can give a
"Probe Error", probably from the two grounds being tied together. So run --log on
a laptop that is on battery, and probe_scope.py on the PC with the ADC board.
--fit lines the two files up by the signal itself, the clocks need not agree.

While recording, hold the probe still for ~10 s at each of 6+ levels, both signs
and zero. The steps between levels are what the alignment works from.

Protocol: AlphaLab's alphaapp_comm_protocol.pdf. This only ever sends identify
(0x01), stream (0x03), acknowledge (0x08) and stop (0xFF). None of those change
settings or stored data on the meter.
"""

import argparse
import csv
import os
import sys
import time

import serial
import serial.tools.list_ports

FTDI_VID = 0x0403               # AlphaLab's software installs the FTDI driver

CMD_ID, CMD_STREAM, CMD_ACK, CMD_STOP = 0x01, 0x03, 0x08, 0xFF
TERMINATE, ACK = 0x07, 0x08


def find_port():
    ports = [p.device for p in serial.tools.list_ports.comports() if p.vid == FTDI_VID]
    if len(ports) == 1:
        return ports[0]
    listing = "\n".join(f"  {p.device}  {p.description}" for p in serial.tools.list_ports.comports())
    sys.exit(("Found no FTDI serial port" if not ports else "Found more than one FTDI port")
             + ". Pick the meter with --port. Ports here:\n" + (listing or "  none"))


def decode_point(b):
    """6 bytes -> value, or None if the meter marked it empty."""
    if b[0] & 0x40:
        return None
    value = int.from_bytes(b[2:6], "big") / 10 ** (b[1] & 0x07)
    return -value if b[1] & 0x08 else value


class AlphaLabUSB:
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=1.5)
        self._send(CMD_STOP)
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.props = self._identify()
        self.headers = [h.strip() for h in self.props.get("TABLE_HEADERS", "").split(",") if h.strip()]
        self.n_fields = len(self.headers) or None

    def _send(self, cmd):
        self.ser.write(bytes([cmd, 0, 0, 0, 0, 0]))

    def _identify(self):
        """'Name=Value:' pairs, sent as 20-byte chunks, each followed by one
        byte: 0x08 = more to come, 0x07 = that was the last."""
        self._send(CMD_ID)
        text = b""
        for _ in range(200):
            chunk = self.ser.read(21)
            if len(chunk) < 21:
                text += chunk
                break
            text += chunk[:20]
            if chunk[20] == TERMINATE:
                break
            self._send(CMD_ACK)
        self.raw_id = text
        clean = "".join(chr(c) if 32 <= c < 127 else "" for c in text)
        return dict(p.split("=", 1) for p in clean.split(":") if "=" in p)

    def read(self):
        """One record -> list of values (None where empty), or None on a bad read."""
        self._send(CMD_STREAM)
        if self.n_fields:
            rec = self.ser.read(self.n_fields * 6 + 1)
        else:                                   # headers unknown: read until it goes quiet
            rec = self.ser.read(1)
            old, self.ser.timeout = self.ser.timeout, 0.05
            rec += self.ser.read(200) if rec else b""
            self.ser.timeout = old
        if len(rec) < 7 or len(rec) % 6 != 1 or rec[-1] not in (ACK, TERMINATE):
            self._send(CMD_STOP)
            time.sleep(0.2)
            self.ser.reset_input_buffer()
            return None
        if self.n_fields is None:
            self.n_fields = len(rec) // 6
        return [decode_point(rec[i:i + 6]) for i in range(0, len(rec) - 1, 6)]

    def label(self, i):
        return self.headers[i] if i < len(self.headers) else f"field {i}"

    def voltage_field(self):
        """Best guess: the first field that isn't a time or a sample count."""
        for i, h in enumerate(self.headers):
            if not any(w in h.lower() for w in ("time", "sample", "index", "count", "#")):
                return i
        return min(1, (self.n_fields or 1) - 1)

    def close(self):
        try:
            self._send(CMD_STOP)
        finally:
            self.ser.close()


# ---------------- calibration ----------------

HOLD_S = 3.0            # steady at least this long to count as a level
TRIM_S = 0.7            # ignored at each end of a hold


def find_holds(usb, analog):
    """usb: [(t, surface V)], analog: [(t, output V)]. Stretches where both stand
    still -> [(output V, surface V, seconds, drift V)]. Using only those means
    the delay between the two paths doesn't matter."""
    if len(usb) < 5 or not analog:
        return []
    good = [(t, u) for t, u in usb if u is not None]
    span = max(u for _, u in good) - min(u for _, u in good)
    tol = max(15.0, 0.01 * span)                 # surface volts
    # 0.2 s averages of the ADC, so its noise doesn't look like movement
    bins = {}
    for t, v in analog:
        bins.setdefault(int(t / 0.2), []).append(v)
    av = {k: sum(v) / len(v) for k, v in bins.items()}

    holds, start = [], 0

    def close_hold(a, b):
        t0, t1 = good[a][0] + TRIM_S, good[b][0] - TRIM_S
        if t1 - t0 < HOLD_S - 2 * TRIM_S:
            return
        u = [x for t, x in good[a:b + 1] if t0 <= t <= t1]
        v = [x for k, x in av.items() if t0 <= k * 0.2 and (k + 1) * 0.2 <= t1]
        if len(u) < 3 or len(v) < 3 or (max(v) - min(v)) * 1e4 > 2 * tol:
            return
        holds.append((sum(v) / len(v), sum(u) / len(u), good[b][0] - good[a][0], max(u) - min(u)))

    lo = hi = good[0][1]
    for i in range(1, len(good)):
        lo2, hi2 = min(lo, good[i][1]), max(hi, good[i][1])
        if hi2 - lo2 > tol or good[i][0] - good[i - 1][0] > 2.0:
            close_hold(start, i - 1)
            start, lo, hi = i, good[i][1], good[i][1]
        else:
            lo, hi = lo2, hi2
    close_hold(start, len(good) - 1)
    return holds


def fit_line(points):
    n = len(points)
    mx, my = sum(p[0] for p in points) / n, sum(p[1] for p in points) / n
    sxx = sum((p[0] - mx) ** 2 for p in points)
    gain = sum((p[0] - mx) * (p[1] - my) for p in points) / sxx
    return gain, my - gain * mx


def report(holds):
    clipped = [h for h in holds if abs(h[0]) > 2.9]
    holds = [h for h in holds if abs(h[0]) <= 2.9]
    if clipped:
        print(f"Left out {len(clipped)} level(s) past the ADC's range.")
    if len(holds) < 3 or max(h[1] for h in holds) - min(h[1] for h in holds) < 200:
        print(f"Only {len(holds)} usable level(s), and they need to span at least 200 V. "
              "Hold still for longer at more levels.")
        for v, u, s, _ in holds:
            print(f"  output {v:+.4f} V   meter {u:+9.1f} V   held {s:.0f} s")
        return None
    gain, off = fit_line(holds)
    print(f"\n{'output V':>10} {'meter V':>10} {'now, x10000':>12} {'after fit':>10} {'left over':>10}")
    worst = 0.0
    for v, u, _, _ in sorted(holds):
        f = gain * v + off
        worst = max(worst, abs(f - u))
        print(f"{v:+10.4f} {u:+10.1f} {v * 1e4:+12.1f} {f:+10.1f} {f - u:+10.1f}")
    print(f"\nsurface volts = {gain:.1f} * output volts {off:+.1f}      (now: 10000 * output volts)")
    print(f"Biggest miss after the fit: {worst:.0f} V over {len(holds)} levels")
    if len(holds) < 5:
        print("That's few levels for judging whether it's really a straight line. 6 or more is better.")
    return gain, off


def load_csv(path, columns):
    with open(path, newline="") as f:
        rows = csv.DictReader(f)
        col = next((c for c in columns if c in (rows.fieldnames or [])), None)
        if col is None:
            sys.exit(f"{path}: expected a column called {' or '.join(columns)}, found {rows.fieldnames}")
        return [(float(r["timestamp"]), float(r[col])) for r in rows if r[col]]


def find_shift(usb, analog, max_shift=900.0):
    """Seconds to add to the ADC's clock so the two match, and how well they then
    do (1 = same shape). Tries every shift, coarse and then fine."""
    import numpy as np
    tu, u = np.array(usb).T
    ta, a = np.array(analog).T
    k = 20                                       # 0.2 s averages, close to the meter's rate
    n = len(a) // k * k
    ta, a = ta[:n].reshape(-1, k).mean(1), a[:n].reshape(-1, k).mean(1)
    # times relative to each file's own start, so a wrong clock can't hide the match
    t0u, t0a = tu[0], ta[0]
    tu, ta = tu - t0u, ta - t0a
    need = 0.5 * min(tu[-1], ta[-1])

    def score(shift):
        t = tu - shift
        ok = (t >= ta[0]) & (t <= ta[-1])
        if ok.sum() < 20 or tu[ok][-1] - tu[ok][0] < need:
            return -1.0
        x, y = np.interp(t[ok], ta, a), u[ok]
        if x.std() == 0 or y.std() == 0:
            return -1.0
        # favor shifts that use more of the recording when the match is about equal
        return float(np.corrcoef(x, y)[0, 1]) - 0.01 * (1 - ok.mean())

    lo, hi = max(-ta[-1], -max_shift), min(tu[-1], max_shift)
    best = max(np.arange(lo, hi, 0.25), key=score)
    best = max(np.arange(best - 0.5, best + 0.5, 0.02), key=score)
    return best + t0u - t0a, score(best)


def fit_files(usb_path, adc_path):
    usb = load_csv(usb_path, ["meter_v"])
    analog = load_csv(adc_path, ["alphalab_out_v", "alphalab_adc_v", "output_v"])
    if len(usb) < 40 or len(analog) < 1000:
        sys.exit("Too little data in one of the files.")
    shift, match = find_shift(usb, analog)
    print(f"Lined up by moving the ADC file {shift:+.2f} s. Match: {match:.4f} (1 is perfect)")
    if match < 0.98:
        print("That's a poor match. These may not be the same run, or there weren't enough\n"
              "clear steps between levels. Don't trust the fit below.")
    report(find_holds(usb, [(t + shift, v) for t, v in analog]))


def log_usb(meter, field, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "alphalab_usb_" + time.strftime("%Y%m%d_%H%M%S") + ".csv")
    n = 0
    print(f"Logging to {path}. Ctrl+C to stop.\n")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["timestamp", "meter_v"])
        try:
            while True:
                t0 = time.time()
                rec = meter.read()
                if rec is None or field >= len(rec) or rec[field] is None:
                    print("\rno reading from the meter      ", end="", flush=True)
                    continue
                w.writerow([f"{(t0 + time.time()) / 2:.4f}", rec[field]])
                f.flush()
                n += 1
                print(f"\r{rec[field]:+9.1f} V   {n} saved   ", end="", flush=True)
        except KeyboardInterrupt:
            print(f"\nSaved {n} readings to {path}")


def calibrate(meter, field, daq_port, out_dir):
    from probe_daq import ProbeDAQ
    os.makedirs(out_dir, exist_ok=True)
    base = os.path.join(out_dir, "alphalab_cal_" + time.strftime("%Y%m%d_%H%M%S"))
    daq = ProbeDAQ(daq_port)
    daq.start_continuous()
    usb, analog, told = [], [], 0
    print("Recording. Hold still ~10 s at each level. Ctrl+C when done.\n")
    try:
        while True:
            t0 = time.time()
            rec = meter.read()
            t = (t0 + time.time()) / 2
            analog += [(f.t, f.alphalab_out) for f in daq.pop_frames()]
            if rec is None or field >= len(rec) or rec[field] is None:
                print("\rno reading from the meter      ", end="", flush=True)
                continue
            usb.append((t, rec[field]))
            if t - told > 0.5:
                told = t
                recent = analog[-20:]
                adc = (f"{sum(v for _, v in recent) / len(recent):+.4f} V" if recent and daq.connected
                       else f"NO DATA ({daq.status})")
                n = len(find_holds(usb, analog))
                print(f"\rmeter {rec[field]:+9.1f} V   output {adc}   levels held: {n}   ", end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        daq.close()
    for name, head, rows in (("usb", "meter_v", usb), ("adc", "output_v", analog)):
        with open(f"{base}_{name}.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["timestamp", head])
            w.writerows((f"{t:.4f}", v) for t, v in rows)
    print(f"Saved {base}_usb.csv and {base}_adc.csv")
    report(find_holds(usb, analog))


def main():
    ap = argparse.ArgumentParser(description="Read the AlphaLab USSVM2 over USB.")
    ap.add_argument("--cal", action="store_true", help="record with the ADC board and fit")
    ap.add_argument("--log", action="store_true", help="save the USB readings to a CSV")
    ap.add_argument("--fit", nargs=2, metavar=("USB_CSV", "ADC_CSV"),
                    help="calibrate from a --log file and a probe_scope.py file")
    ap.add_argument("--port", help="the meter's port (default: find it)")
    ap.add_argument("--daq-port", help="the ADC board's port (default: find it)")
    ap.add_argument("--field", type=int, help="which value is the voltage, if the guess is wrong")
    ap.add_argument("--out", default="probe_data")
    args = ap.parse_args()

    if args.fit:
        fit_files(*args.fit)
        return

    port = args.port or find_port()
    meter = AlphaLabUSB(port)
    print(f"Meter on {port}")
    if meter.props:
        for k, v in meter.props.items():
            print(f"  {k} = {v}")
    else:
        print(f"  it didn't identify itself. Raw reply: {meter.raw_id!r}")
    try:
        first = meter.read() or meter.read()
        if first is None:
            sys.exit("The meter isn't streaming. Is it on? Paste everything above to Claude.")
        field = meter.voltage_field() if args.field is None else args.field
        print("One record:")
        for i, v in enumerate(first):
            print(f"  [{i}] {meter.label(i)} = {v}{'   <- using this one' if i == field else ''}")
        print("Check that against the screen. If it's the wrong one, add --field N.\n")
        if args.log:
            log_usb(meter, field, args.out)
            return
        if args.cal:
            calibrate(meter, field, args.daq_port, args.out)
            return
        n, t0 = 0, time.time()
        while True:
            rec = meter.read()
            n += rec is not None
            shown = "bad read" if rec is None or field >= len(rec) or rec[field] is None else f"{rec[field]:+9.1f} V"
            print(f"\r{shown}   {n / (time.time() - t0):5.1f} readings/s   ", end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        meter.close()


if __name__ == "__main__":
    main()