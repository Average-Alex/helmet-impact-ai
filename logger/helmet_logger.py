"""
Helmet Impact Logger
====================
Records one drop at a time from the receiver ESP32 and saves it with a clear name.

    python logger/helmet_logger.py                # finds the receiver automatically
    python logger/helmet_logger.py --trigger 5    # needs a harder hit (in g) to count as an impact
    python logger/helmet_logger.py --port COM7    # pick the port yourself

Recording is automatic: press Enter to ARM, take your time, drop. The logger waits for the
impact and keeps 0.5 s before it and 1.5 s after it.

Where things are saved (inside the project folder):
    data/drops/20cm_front_trial01.csv    <- every sample from one drop (calibrated, helmet directions)
    data/drop_log.csv                     <- one line per drop: setup, peaks, warnings, notes
    data/calibrations/cal_<date>.json     <- each calibration (which one a drop used is in the log)

Columns in a drop file (all calibrated, in HELMET directions, not sensor directions):
    fwd = towards the face, left = towards the left ear, up = towards the crown
    roll = rotation about fwd, pitch = rotation about left, yaw = rotation about up
"""

import argparse
import csv
import datetime
import math
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing. Install it with:  pip install pyserial")

import calibration

try:
    import msvcrt  # Windows keyboard access
except ImportError:
    msvcrt = None


def flush_keys():
    """Throw away keys pressed earlier, so they can't answer the next question by accident."""
    if msvcrt:
        while msvcrt.kbhit():
            msvcrt.getwch()


def key_pressed():
    if msvcrt and msvcrt.kbhit():
        flush_keys()
        return True
    return False

BAUD = 115200
ESPRESSIF_USB_VID = 0x303A

# Sensor ranges (what the firmware sets) and when to warn about clipping.
EXT_RANGE_G = 64.0       # KX134
INT_RANGE_G = 16.0       # LSM6DSO accelerometer
GYRO_RANGE_DPS = 2000.0  # LSM6DSO gyroscope
WARN_FRACTION = 0.97     # warn at 97% of the range: 62.1 g, 15.5 g, 1940 deg/s

ZONES = ["front", "left", "right", "rear", "top"]
CAL_SECONDS = 2.0        # how long each calibration position is recorded
PRE_IMPACT_MS = 500      # kept from before the impact
POST_IMPACT_MS = 1500    # kept from after the impact
IMPACT_CHECK_BEFORE_MS = 30   # no data may be missing from 30 ms before the trigger...
IMPACT_CHECK_AFTER_MS = 50    # ...to 50 ms after it

PROJECT_DIR = Path(__file__).resolve().parent.parent
DATA_DIR = PROJECT_DIR / "data"
DROPS_DIR = DATA_DIR / "drops"
CAL_DIR = DATA_DIR / "calibrations"
LOG_FILE = DATA_DIR / "drop_log.csv"

DROP_COLUMNS = [
    "timestamp_ms",
    "ext_fwd_g", "ext_left_g", "ext_up_g", "ext_mag_g",
    "int_fwd_g", "int_left_g", "int_up_g", "int_mag_g",
    "int_roll_dps", "int_pitch_dps", "int_yaw_dps", "int_gyro_dps",
]
LOG_COLUMNS = [
    "file", "saved_at", "height_cm", "zone", "trial", "surface", "tilt_deg",
    "ext_peak_g", "int_peak_g", "int_gyro_peak_dps",
    "ext_max_axis_g", "int_max_axis_g", "gyro_max_axis_dps",
    "ext_clipped", "int_clipped", "gyro_clipped",
    "ext_missing_pct", "int_missing_pct", "impact_gap_ms", "calibration", "note",
]

os.system("")  # turns on colours in the Windows terminal
RED, YELLOW, GREEN, BOLD, RESET = "\033[91m", "\033[93m", "\033[92m", "\033[1m", "\033[0m"


# --------------------------------------------------------------------------
# Talking to the receiver board
# --------------------------------------------------------------------------
def open_port(name):
    """Open without toggling DTR/RTS, which could reset the ESP32."""
    ser = serial.Serial()
    ser.port = name
    ser.baudrate = BAUD
    ser.timeout = 0.1
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def find_receiver_port():
    ports = [p.device for p in list_ports.comports() if p.vid == ESPRESSIF_USB_VID]
    if not ports:
        sys.exit(f"{RED}No ESP32 found. Plug the receiver board into the laptop and try again.{RESET}")
    if len(ports) == 1:
        return ports[0]
    # Several ESP32s plugged in: listen to each one and pick the one sending #STATUS.
    print(f"Several ESP32 boards found ({', '.join(ports)}). Looking for the receiver...")
    for name in ports:
        try:
            with open_port(name) as ser:
                end, seen = time.time() + 2.5, b""
                while time.time() < end:
                    seen += ser.read(ser.in_waiting or 1)
                    if b"#STATUS" in seen:
                        return name
        except serial.SerialException:
            pass
    sys.exit(f"{RED}None of {', '.join(ports)} is the receiver. Check it has the receiver program.{RESET}")


class ReceiverLink:
    """Reads the receiver in the background so no samples are missed while you type."""

    def __init__(self, port):
        self.ser = open_port(port)
        self.lock = threading.Lock()
        self.recording = False
        self.clip_warnings = True
        self.ext = {}   # ms -> raw (x, y, z) in g, sensor axes
        self.int = {}   # ms -> raw (x, y, z, gx, gy, gz), sensor axes
        self.warned = set()
        self.status = None
        self.status_time = 0.0
        self.alive = True
        # Impact-triggered recording
        self.armed = False
        self.trigger_g = 3.0
        self.trigger_ms = None
        self.ext_buf = deque()
        self.int_buf = deque()
        threading.Thread(target=self._read_loop, daemon=True).start()

    def _read_loop(self):
        pending = b""
        while self.alive:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException:
                print(f"\n{RED}Lost connection to the receiver. Check its USB cable, then restart.{RESET}")
                self.alive = False
                return
            if not chunk:
                continue
            pending += chunk
            *lines, pending = pending.split(b"\n")
            with self.lock:
                for raw in lines:
                    self._handle(raw.decode(errors="ignore").strip())

    def _handle(self, line):
        parts = line.split(",")
        try:
            if parts[0] == "E" and len(parts) == 5:
                if self.recording or self.armed:
                    ms = int(parts[1])
                    x, y, z = map(float, parts[2:5])
                    if self.recording:
                        self.ext[ms] = (x, y, z)
                    if self.armed:
                        self._buffer(self.ext_buf, ms, (x, y, z))
                    self._clip_check("ext", max(abs(x), abs(y), abs(z)), EXT_RANGE_G, "g",
                                     "EXTERNAL sensor (KX134)")
            elif parts[0] == "I" and len(parts) == 8:
                if self.recording or self.armed:
                    ms = int(parts[1])
                    v = tuple(map(float, parts[2:8]))
                    if self.recording:
                        self.int[ms] = v
                    if self.armed:
                        self._buffer(self.int_buf, ms, v)
                    self._clip_check("int", max(abs(a) for a in v[:3]), INT_RANGE_G, "g",
                                     "INTERNAL sensor (LSM6DSO)")
                    self._clip_check("gyro", max(abs(a) for a in v[3:]), GYRO_RANGE_DPS, "deg/s",
                                     "GYROSCOPE")
            elif parts[0] == "#STATUS" and len(parts) == 6:
                self.status = tuple(int(p) for p in parts[1:])
                self.status_time = time.time()
        except ValueError:
            pass  # a half-received line; skip it

    def _clip_check(self, key, value, limit, unit, name):
        """Real-time warning the moment a reading reaches the top of the sensor's range."""
        if self.clip_warnings and value >= WARN_FRACTION * limit and key not in self.warned:
            self.warned.add(key)
            print(f"{RED}{BOLD}  !! CLIPPING: {name} hit {value:.1f} {unit} "
                  f"(max {limit:g}). The real peak was probably higher.{RESET}")

    def start_recording(self):
        with self.lock:
            self.ext, self.int, self.warned = {}, {}, set()
            self.recording = True

    def stop_recording(self):
        with self.lock:
            self.recording = False
            return self.ext, self.int

    def capture(self, seconds):
        self.start_recording()
        time.sleep(seconds)
        return self.stop_recording()

    # ---- impact-triggered recording ----
    def _buffer(self, buf, ms, v):
        buf.append((ms, v))
        if self.trigger_ms is None:
            # Not triggered yet: keep only the last PRE_IMPACT_MS, and watch for an impact.
            while buf and buf[0][0] < ms - PRE_IMPACT_MS - 100:
                buf.popleft()
            mag = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
            if abs(mag - 1.0) >= self.trigger_g:   # at rest = 1 g; free fall = 0 g; impact = big
                self.trigger_ms = ms

    def arm(self, trigger_g):
        with self.lock:
            self.ext_buf.clear()
            self.int_buf.clear()
            self.trigger_ms = None
            self.trigger_g = trigger_g
            self.warned = set()
            self.armed = True

    def disarm(self):
        with self.lock:
            self.armed = False

    def wait_for_impact(self, timeout_s, cancel_check=lambda: False):
        """Returns (ext, int) dicts around the impact, "cancelled", or None if timed out."""
        start = time.time()
        while self.trigger_ms is None:
            if cancel_check():
                self.disarm()
                return "cancelled"
            if not self.alive or time.time() - start > timeout_s:
                self.disarm()
                return None
            time.sleep(0.02)
        time.sleep(POST_IMPACT_MS / 1000 + 0.25)  # let the after-impact data arrive
        with self.lock:
            self.armed = False
            t = self.trigger_ms
            lo, hi = t - PRE_IMPACT_MS, t + POST_IMPACT_MS
            ext = {ms: v for ms, v in self.ext_buf if lo <= ms <= hi}
            intd = {ms: v for ms, v in self.int_buf if lo <= ms <= hi}
        return ext, intd

    def status_text(self):
        if not self.alive:
            return f"{RED}Receiver disconnected{RESET}"
        if self.status is None or time.time() - self.status_time > 3:
            return f"{RED}Receiver not responding{RESET}"
        ext_hz, int_hz = self.status[0], self.status[1]

        def one(name, hz):
            return f"{GREEN}{name}: OK ({hz}/s){RESET}" if hz > 0 else f"{RED}{name}: NO DATA{RESET}"

        return one("External KX134", ext_hz) + "   " + one("Internal LSM6DSO", int_hz)


# --------------------------------------------------------------------------
# Calibration
# --------------------------------------------------------------------------
def run_calibration(rx):
    print(f"\n{BOLD}Calibration (about 1 minute){RESET}")
    print("  Mount both sensors in the helmet exactly as they'll be for the drops.")
    print("  You'll put the helmet in 6 positions. In each one, prop it up so it can't")
    print("  wobble (a box or rolled towel helps), let go, then press Enter.")
    print("  Redo calibration any time a sensor is moved or re-taped.\n")

    rx.clip_warnings = False
    pose_means = {}
    try:
        for n, (key, instruction, _, _) in enumerate(calibration.POSES, start=1):
            while True:
                input(f"  [{n}/6] {BOLD}{instruction}{RESET}\n        Let go, then press Enter...")
                print("        Hold still...", end="", flush=True)
                time.sleep(0.7)  # let it settle after the key press
                ext, intd = rx.capture(CAL_SECONDS)
                means, problem = calibration.summarize_pose(ext, intd)
                if problem:
                    print(f"\r        {YELLOW}{problem}{RESET}")
                    continue
                print(f"\r        {GREEN}Got it.{RESET}          ")
                pose_means[key] = means
                break
    finally:
        rx.clip_warnings = True

    cal = calibration.solve(pose_means)
    print(f"\n{BOLD}  Sensor directions found:{RESET}")
    for line in calibration.describe(cal):
        print("    " + line)

    problems = cal["ext"]["problems"] + cal["int"]["problems"]
    if problems:
        print(f"\n  {YELLOW}Possible problems:{RESET}")
        for p in problems:
            print(f"    {YELLOW}- {p}{RESET}")
        if input("  Save this calibration anyway? (y = yes, Enter = redo later): ").strip().lower() != "y":
            print("  Not saved.")
            return None, None
    path = calibration.save(cal, CAL_DIR)
    print(f"  {GREEN}Saved {path.relative_to(PROJECT_DIR)}{RESET}")
    return cal, path


def choose_calibration(rx):
    cal, path = calibration.load_latest(CAL_DIR)
    if cal:
        print(f"\n{BOLD}Last calibration:{RESET} {cal['created']}")
        for line in calibration.describe(cal):
            print("    " + line)
        ans = input("  Enter = use it   c = calibrate again (do this if a sensor was moved)\n> ").strip().lower()
        if ans != "c":
            return cal, path
    else:
        print(f"\n{YELLOW}No calibration yet - this needs doing once before the first drop.{RESET}")
    while True:
        cal, path = run_calibration(rx)
        if cal:
            return cal, path
        input("  Press Enter to start calibration again...")


# --------------------------------------------------------------------------
# Building and saving one drop
# --------------------------------------------------------------------------
def magnitude(values):
    return math.sqrt(sum(v * v for v in values))


def build_drop(ext_raw, int_raw, cal):
    """Calibrate both sensors and merge them onto one timeline (they share the receiver's clock)."""
    all_ms = sorted(set(ext_raw) | set(int_raw))
    if not all_ms:
        return [], None
    t0 = all_ms[0]

    # Clipping is judged on the raw sensor axes - that's where the sensor's limit is.
    def axis_max(data, sl):
        return max((max(abs(a) for a in v[sl]) for v in data.values()), default=0.0)

    ext_axis = axis_max(ext_raw, slice(0, 3))
    int_axis = axis_max(int_raw, slice(0, 3))
    gyro_axis = axis_max(int_raw, slice(3, 6))
    ext_clipped = ext_axis >= WARN_FRACTION * EXT_RANGE_G
    int_clipped = int_axis >= WARN_FRACTION * INT_RANGE_G
    gyro_clipped = gyro_axis >= WARN_FRACTION * GYRO_RANGE_DPS

    ext = {ms: calibration.accel_to_helmet(v, cal["ext"]) for ms, v in ext_raw.items()}
    intd = {ms: calibration.accel_to_helmet(v[:3], cal["int"]) + calibration.gyro_to_helmet(v[3:], cal["int"])
            for ms, v in int_raw.items()}

    rows = []
    for ms in all_ms:
        row = [ms - t0]
        e = ext.get(ms)
        row += [*(round(a, 3) for a in e), round(magnitude(e), 3)] if e else [""] * 4
        i = intd.get(ms)
        if i:
            row += [*(round(a, 3) for a in i[:3]), round(magnitude(i[:3]), 3),
                    *(round(a, 1) for a in i[3:]), round(magnitude(i[3:]), 1)]
        else:
            row += [""] * 8
        rows.append(row)

    def peak(data, pick):
        if not data:
            return 0.0, 0
        ms = max(data, key=lambda k: pick(data[k]))
        return pick(data[ms]), ms - t0

    ext_peak, ext_peak_t = peak(ext, magnitude)
    int_peak, int_peak_t = peak(intd, lambda v: magnitude(v[:3]))
    gyro_peak, _ = peak(intd, lambda v: magnitude(v[3:]))
    span = all_ms[-1] - all_ms[0] + 1

    stats = {
        "ext_peak_g": round(ext_peak, 2),
        "ext_peak_t": ext_peak_t,
        "int_peak_g": round(int_peak, 2),
        "int_peak_t": int_peak_t,
        "int_gyro_peak_dps": round(gyro_peak, 1),
        "ext_max_axis_g": round(ext_axis, 2),
        "int_max_axis_g": round(int_axis, 2),
        "gyro_max_axis_dps": round(gyro_axis, 1),
        "ext_clipped": ext_clipped,
        "int_clipped": int_clipped,
        "gyro_clipped": gyro_clipped,
        "ext_missing_pct": round(100 * (1 - len(ext_raw) / span), 1),
        "int_missing_pct": round(100 * (1 - len(int_raw) / span), 1),
        "impact_gap_ms": impact_gap_ms(ext_raw, int_raw, t0),
    }
    return rows, stats


def impact_gap_ms(ext_raw, int_raw, t0):
    """How many milliseconds of data are missing right around the impact (either sensor).
    Gaps here can hide the real peak; gaps in the free fall before it don't matter."""
    lo, hi = t0 + PRE_IMPACT_MS - IMPACT_CHECK_BEFORE_MS, t0 + PRE_IMPACT_MS + IMPACT_CHECK_AFTER_MS
    missing = 0
    for ms in range(lo, hi + 1):
        if ms not in ext_raw or ms not in int_raw:
            missing += 1
    return missing


def print_summary(stats):
    print(f"\n{BOLD}  Result{RESET}")
    print(f"    External (KX134) peak:      {stats['ext_peak_g']:7.2f} g      at {stats['ext_peak_t']} ms")
    print(f"    Internal (LSM6DSO) peak:    {stats['int_peak_g']:7.2f} g      at {stats['int_peak_t']} ms")
    print(f"    Internal rotation peak:     {stats['int_gyro_peak_dps']:7.1f} deg/s")

    def headroom(value, limit, unit):
        pct = 100 * value / limit
        colour = RED if pct >= 97 else YELLOW if pct >= 80 else GREEN
        return f"{colour}{value:7.2f} {unit} of {limit:g} ({pct:.0f}% of limit){RESET}"

    print("    Biggest single axis (this is what clips):")
    print(f"      External KX134:   {headroom(stats['ext_max_axis_g'], EXT_RANGE_G, 'g')}")
    print(f"      Internal LSM6DSO: {headroom(stats['int_max_axis_g'], INT_RANGE_G, 'g')}")
    print(f"      Gyroscope:        {headroom(stats['gyro_max_axis_dps'], GYRO_RANGE_DPS, 'deg/s')}")
    print(f"    Data received:  external {100 - stats['ext_missing_pct']:.1f}%   "
          f"internal {100 - stats['int_missing_pct']:.1f}%")
    for key, name in [("ext_clipped", "External"), ("int_clipped", "Internal"), ("gyro_clipped", "Gyroscope")]:
        if stats[key]:
            print(f"    {RED}!! {name} sensor clipped - its peak is a minimum, not the true value.{RESET}")
    if stats["impact_gap_ms"] > 0:
        print(f"    {RED}!! {stats['impact_gap_ms']} ms of data missing right at the impact - the real peak "
              f"may be hidden. Throw this drop away (n) and redo it.{RESET}")
    for key, name in [("ext_missing_pct", "External"), ("int_missing_pct", "Internal")]:
        if stats[key] > 5:
            print(f"    {YELLOW}!  {name} sensor missed {stats[key]}% of samples. "
                  f"Check its battery/USB and distance.{RESET}")


def file_name(height, zone, trial):
    return f"{height}cm_{zone}_trial{trial:02d}.csv"


def next_trial(height, zone):
    n = 1
    while (DROPS_DIR / file_name(height, zone, n)).exists():
        n += 1
    return n


def save_drop(rows, stats, setup, trial, cal_path, note):
    DROPS_DIR.mkdir(parents=True, exist_ok=True)
    name = file_name(setup["height"], setup["zone"], trial)
    with open(DROPS_DIR / name, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(DROP_COLUMNS)
        w.writerows(rows)

    new_log = not LOG_FILE.exists()
    with open(LOG_FILE, "a", newline="") as f:
        w = csv.writer(f)
        if new_log:
            w.writerow(LOG_COLUMNS)
        w.writerow([
            name, datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            setup["height"], setup["zone"], trial, setup["surface"], setup["tilt"],
            stats["ext_peak_g"], stats["int_peak_g"], stats["int_gyro_peak_dps"],
            stats["ext_max_axis_g"], stats["int_max_axis_g"], stats["gyro_max_axis_dps"],
            "YES" if stats["ext_clipped"] else "no",
            "YES" if stats["int_clipped"] else "no",
            "YES" if stats["gyro_clipped"] else "no",
            stats["ext_missing_pct"], stats["int_missing_pct"], stats["impact_gap_ms"], cal_path.name, note,
        ])
    return name


# --------------------------------------------------------------------------
# Questions for the user
# --------------------------------------------------------------------------
def ask_height(current=None):
    hint = f" [Enter = keep {current}]" if current else ""
    while True:
        txt = input(f"  Drop height in cm{hint}: ").strip()
        if not txt and current:
            return current
        if txt.isdigit() and int(txt) > 0:
            return int(txt)
        print("  Please type a whole number, like 20")


def ask_zone(current=None):
    choices = "  ".join(f"{i + 1}={z}" for i, z in enumerate(ZONES))
    hint = f" [Enter = keep {current}]" if current else ""
    while True:
        txt = input(f"  Impact zone ({choices}){hint}: ").strip().lower()
        if not txt and current:
            return current
        if txt.isdigit() and 1 <= int(txt) <= len(ZONES):
            return ZONES[int(txt) - 1]
        if txt in ZONES:
            return txt
        print(f"  Please pick one of: {', '.join(ZONES)}")


def ask_surface(current=None):
    hint = f" [Enter = keep {current}]" if current else ""
    while True:
        txt = input(f"  Impact surface, e.g. concrete, steel plate, foam pad{hint}: ").strip()
        if not txt and current:
            return current
        if txt:
            return txt.replace(",", " ")


def ask_tilt(current=None):
    hint = f" [Enter = keep {current}]" if current is not None else " [Enter = 0]"
    while True:
        txt = input(f"  Helmet tilt angle in degrees (0 = that zone hits flat){hint}: ").strip()
        if not txt:
            return current if current is not None else 0
        try:
            return float(txt) if "." in txt else int(txt)
        except ValueError:
            print("  Please type a number, like 0 or 15")


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Record helmet drop tests.")
    parser.add_argument("--port", help="receiver COM port, e.g. COM7 (found automatically if left out)")
    parser.add_argument("--trigger", type=float, default=3.0,
                        help="how hard a hit (in g, above normal gravity) counts as the impact (default 3)")
    parser.add_argument("--timeout", type=float, default=180,
                        help="seconds to wait for an impact before giving up (default 180)")
    args = parser.parse_args()

    print(f"{BOLD}Helmet Impact Logger{RESET}")
    port = args.port or find_receiver_port()
    print(f"Receiver on {port}. Data folder: {DATA_DIR}")
    rx = ReceiverLink(port)

    end = time.time() + 4
    while rx.status is None and time.time() < end:
        time.sleep(0.1)
    print(rx.status_text())

    cal, cal_path = choose_calibration(rx)

    print(f"\n{BOLD}Drop setup{RESET}  (keep surface and tilt the SAME for every trial in a zone)")
    setup = {"height": ask_height(), "zone": ask_zone(), "surface": ask_surface(), "tilt": ask_tilt()}

    while rx.alive:
        trial = next_trial(setup["height"], setup["zone"])
        flush_keys()
        print(f"\n{rx.status_text()}")
        print(f"{BOLD}[{setup['height']} cm | {setup['zone']} | trial {trial} | "
              f"{setup['surface']} | tilt {setup['tilt']} deg]{RESET}")
        cmd = input("Enter = record   h = height   z = zone   s = surface/tilt   "
                    "c = calibrate   q = quit\n> ").strip().lower()
        if cmd == "q":
            break
        if cmd == "h":
            setup["height"] = ask_height(setup["height"])
            continue
        if cmd == "z":
            setup["zone"] = ask_zone(setup["zone"])
            continue
        if cmd == "s":
            setup["surface"] = ask_surface(setup["surface"])
            setup["tilt"] = ask_tilt(setup["tilt"])
            continue
        if cmd == "c":
            new_cal, new_path = run_calibration(rx)
            if new_cal:
                cal, cal_path = new_cal, new_path
            continue
        if cmd:
            print("  Unknown command.")
            continue

        flush_keys()
        rx.arm(args.trigger)
        print(f"\n{BOLD}{GREEN}  ARMED - take your time and drop when ready.{RESET}")
        print("  It records automatically when the helmet hits.  (press any key = cancel, back to menu)")
        try:
            result = rx.wait_for_impact(args.timeout, cancel_check=key_pressed)
        except KeyboardInterrupt:
            result = "cancelled"
        if result == "cancelled":
            rx.disarm()
            print(f"  {YELLOW}Cancelled - back to the menu.{RESET}")
            continue
        if result is None:
            print(f"  {YELLOW}No impact detected after {args.timeout:g} s - cancelled.{RESET}")
            continue
        print(f"  {GREEN}Impact detected!{RESET} Kept 0.5 s before and 1.5 s after.")
        ext_raw, int_raw = result
        rows, stats = build_drop(ext_raw, int_raw, cal)
        if not rows:
            print(f"  {RED}No data arrived. Are both sensor boards powered on?{RESET}")
            continue
        print_summary(stats)

        flush_keys()
        answer = input("\n  Save this drop?  Enter = save   n = throw away   "
                       "or type a note and press Enter\n> ").strip()
        if answer.lower() == "n":
            print(f"  {YELLOW}Discarded. Trial {trial} will be repeated.{RESET}")
            continue
        name = save_drop(rows, stats, setup, trial, cal_path, answer)
        print(f"  {GREEN}Saved data/drops/{name}{RESET}")

    rx.alive = False
    print("Bye! Your drops are in", DROPS_DIR)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.")
