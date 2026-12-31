"""
probe_daq.py - ProbeDAQ, the PC side of the probe_daq board (XIAO ESP32-C6 +
MAX1032, reading the Statiron DSF601 and the AlphaLab USSVM2 over USB).
Firmware: ../probe_daq_fw/probe_daq_fw.ino

Drop-in for the removed MCC118 DAQController. Same interface:
    start_continuous()   sample on a background thread (reconnects by itself)
    pop_new_samples()    return + clear buffered (timestamp, charge)
    stop_scan(), close()
"charge" is the AlphaLab in surface volts, the same units as the older
raster_data files. Pass primary="statiron" to use the Statiron instead.

For both channels at once, use pop_frames(). The two buffers are separate, so
a plot and a raster can both read from one ProbeDAQ.

    python3 probe_daq.py        quick check: prints readings in the terminal
"""

import threading
import time
from collections import deque, namedtuple

import serial
import serial.tools.list_ports

ESPRESSIF_VID = 0x303A          # built-in USB of the ESP32-C6
STALE_S = 1.0                   # no data for this long = treat as disconnected
CLOCK_WINDOW_S = 20.0           # see _host_time()
CLOCK_SETTLE_FRAMES = 20        # skipped after connecting, while that settles
BUFFER_FRAMES = 60000           # 10 min at 100 frames/s, if nobody reads

# t: host time (time.time() style), middle of the averaging window
# *_out: volts at the instrument's analog output
# *_v:   volts on the surface being measured
# *_clip: the ADC or the instrument was out of range during this frame
Frame = namedtuple("Frame", "t statiron_out alphalab_out statiron_v alphalab_v "
                            "statiron_clip alphalab_clip")

# MAX1032 range code -> full-scale volts (+/-)
_RANGES = {1: 3.072, 4: 6.144}


def _code_to_volts(code, range_code):
    return (code - 8192) * _RANGES[range_code] / 8192


def statiron_surface(v_out):
    """DSF601 type A: 0.5 to 4.5 V out = -2 to +2 kV, 2.5 V = 0."""
    return (v_out - 2.5) * 1000.0


def alphalab_surface(v_out):
    """USSVM2: 1 V out = 10 kV."""
    return v_out * 10000.0


def parse_line(line):
    """One 'D,...*XX' line -> (seq, t_us, fields...) or None if it is damaged."""
    body, star, check = line.strip().rpartition("*")
    if not star or not body.startswith("D,"):
        return None
    x = 0
    for ch in body.encode("ascii", "replace"):
        x ^= ch
    try:
        if x != int(check, 16):
            return None
        f = body.split(",")
        if len(f) != 11:
            return None
        rng = int(f[3])
        if rng not in _RANGES:
            return None
        return (int(f[1]), int(f[2]), rng,
                float(f[4]), int(f[5]), int(f[6]),
                float(f[7]), int(f[8]), int(f[9]))
    except ValueError:
        return None


def find_ports():
    """Serial ports that could be the XIAO. Never matches the Octopus or the
    CNC's Pico, which have other USB vendor IDs."""
    return [p.device for p in serial.tools.list_ports.comports()
            if p.vid == ESPRESSIF_VID]


class ProbeDAQ:
    def __init__(self, port=None, statiron_raw=False, primary="alphalab"):
        """port: e.g. "/dev/ttyACM2". Default: find it by USB vendor ID.
        statiron_raw: True if JP1 is set to RAW instead of BUF.
        primary: which sensor pop_new_samples() returns."""
        if primary not in ("alphalab", "statiron"):
            raise ValueError("primary must be 'alphalab' or 'statiron'")
        self.port = port
        self.statiron_raw = statiron_raw
        self.primary = primary
        self.status = "not started"     # plain text, for a label in a GUI
        self.self_test_ok = None        # None until the board has reported
        self.bad_lines = 0
        self.missed_frames = 0
        self._frames = deque(maxlen=BUFFER_FRAMES)
        self._samples = deque(maxlen=BUFFER_FRAMES)
        self._stop = threading.Event()
        self._thread = None
        self._last_frame_at = None

    # ---------------- public ----------------

    def start_continuous(self):
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def pop_new_samples(self):
        """[(timestamp, surface volts), ...] for the primary sensor."""
        return self._drain(self._samples)

    def pop_frames(self):
        """[Frame, ...] with both sensors."""
        return self._drain(self._frames)

    @property
    def connected(self):
        return (self._last_frame_at is not None
                and time.monotonic() - self._last_frame_at < STALE_S)

    def stop_scan(self):
        self._stop.set()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=2)
        self.status = "stopped"

    def close(self):
        self.stop_scan()

    # ---------------- background thread ----------------

    @staticmethod
    def _drain(buf):
        out = []
        while True:
            try:
                out.append(buf.popleft())
            except IndexError:
                return out

    def _run(self):
        while not self._stop.is_set():
            ports = [self.port] if self.port else find_ports()
            if not ports:
                self.status = "board not found, is it plugged in?"
            for port in ports:
                if self._stop.is_set():
                    return
                try:
                    self._read_port(port)
                except (serial.SerialException, OSError) as e:
                    self.status = f"{port}: {e}"
            self._stop.wait(1.0)

    def _read_port(self, port):
        """Returns when the port goes quiet, raises if it disappears."""
        self.status = f"connecting to {port}"
        with serial.Serial(port, 115200, timeout=0.25, write_timeout=1,
                           exclusive=True) as ser:
            ser.reset_input_buffer()
            ser.write(b"r?" if self.statiron_raw else b"b?")
            want_range = 4 if self.statiron_raw else 1
            clock = deque()
            last_seq = None
            last_t = 0.0
            last_good = time.monotonic()
            pending = b""
            while not self._stop.is_set():
                pending += ser.readline()
                now, mono = time.time(), time.monotonic()
                if mono - last_good > 2.0:
                    self.status = f"{port}: no data from the board"
                    return
                if not pending.endswith(b"\n"):
                    continue                    # timeout mid-line, keep the piece
                line, pending = pending.decode("ascii", "replace"), b""

                if line.startswith("# probe_daq"):
                    self.self_test_ok = "selftest=ok" in line
                    print(f"[probe_daq] {line.strip()[2:]}")
                    continue
                if line.startswith("#"):
                    continue
                rec = parse_line(line)
                if rec is None:
                    self.bad_lines += 1
                    continue
                seq, t_us, rng = rec[:3]
                last_good = mono
                if rng != want_range:           # the board restarted on its default
                    ser.write(b"r" if self.statiron_raw else b"b")
                    continue
                if last_seq is not None and seq > last_seq:
                    self.missed_frames += seq - last_seq - 1
                elif last_seq is not None:      # counter went back: board restarted
                    clock.clear()
                    ser.write(b"?")
                last_seq = seq
                self._last_frame_at = mono
                self.status = f"{port}" + ("" if self.self_test_ok is not False
                                           else ": ADC SELF-TEST FAILED, do not trust this")
                t = self._host_time(clock, t_us * 1e-6, now)
                if len(clock) < CLOCK_SETTLE_FRAMES:
                    continue
                t = last_t = max(t, last_t + 1e-4)      # never step backwards
                frame = self._to_frame(t, rec)
                self._frames.append(frame)
                self._samples.append((frame.t, frame.alphalab_v if self.primary == "alphalab"
                                      else frame.statiron_v))

    @staticmethod
    def _host_time(clock, t_board, now):
        """Board clock -> PC clock. USB only ever adds delay, so the smallest
        (arrival - board time) seen lately is the best estimate of the offset.
        That keeps the board's even spacing instead of USB's jitter. A frame is
        stamped mid-window but sent at the end, so half a window comes off too."""
        clock.append((t_board, now - t_board))
        while clock[0][0] < t_board - CLOCK_WINDOW_S:
            clock.popleft()
        half = 0.0
        if len(clock) > 1:
            period = (clock[-1][0] - clock[0][0]) / (len(clock) - 1)
            half = 0.45 * min(period, 0.05)
        return t_board + min(c[1] for c in clock) - half

    @staticmethod
    def _to_frame(t, rec):
        _, _, rng, a0, lo0, hi0, a1, lo1, hi1 = rec
        # The board halves the Statiron before the buffer, raw mode skips that
        gain = 2.0 if rng == 1 else 1.0
        st = gain * _code_to_volts(a0, rng)
        al = _code_to_volts(a1, 1)
        return Frame(t, st, al, statiron_surface(st), alphalab_surface(al),
                     lo0 < 8 or hi0 > 16375 or not 0.4 < st < 4.6,
                     lo1 < 8 or hi1 > 16375 or abs(al) > 2.1)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Print live probe readings.")
    ap.add_argument("--port")
    ap.add_argument("--statiron-raw", action="store_true", help="JP1 is on RAW")
    args = ap.parse_args()
    daq = ProbeDAQ(args.port, statiron_raw=args.statiron_raw)
    daq.start_continuous()
    try:
        while True:
            time.sleep(0.5)
            fr = daq.pop_frames()
            if not fr:
                print(f"no data ({daq.status})")
                continue
            f = fr[-1]
            print(f"Statiron {f.statiron_out:+.3f} V out = {f.statiron_v:+7.0f} V"
                  f"{' CLIP' if f.statiron_clip else ''}   |   "
                  f"AlphaLab {f.alphalab_out:+.4f} V out = {f.alphalab_v:+7.0f} V"
                  f"{' CLIP' if f.alphalab_clip else ''}   |   {len(fr) * 2} Hz")
    except KeyboardInterrupt:
        pass
    finally:
        daq.close()
