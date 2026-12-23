"""
Helmet Impact Logger
====================
Records one drop at a time from the receiver ESP32 and saves it with a clear name.

    python helmet.py                              # the main menu - easiest way in
    python logger/helmet_logger.py                # straight to recording drops
    python logger/helmet_logger.py --check        # live sensor readings, no recording
    python logger/helmet_logger.py --calibrate    # calibration only
    python logger/helmet_logger.py --progress     # how many drops so far (no boards needed)
    python logger/helmet_logger.py --target 30    # aim for 30 good drops per height and zone
    python logger/helmet_logger.py --trigger 5    # needs a harder hit (in g) to count as an impact
    python logger/helmet_logger.py --port COM7    # pick the port yourself

Recording is automatic: press Enter to ARM, take your time, drop. The logger waits for the
impact and keeps 0.5 s before it and 1.5 s after it.

Where things are saved (inside the project folder):
    data/200g/drops/20cm_front_trial01.csv <- every sample from one drop (calibrated, helmet directions)
    data/200g/drop_log.csv                 <- one line per drop: setup, peaks, warnings, notes
    data/200g/calibrations/cal_<date>.json <- each calibration (which one a drop used is in the log)
The first 115 drops, made with the old 16 g inside sensor, are untouched in data/.

Columns in a drop file (all calibrated, in HELMET directions, not sensor directions):
    ext = outside sensor (shell), int = inside sensor (head)
    fwd = towards the face, left = towards the left ear, up = towards the crown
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


def read_key():
    """The key being pressed right now (lower case), or "" if none."""
    return msvcrt.getwch().lower() if msvcrt and msvcrt.kbhit() else ""


def beep(*notes):
    """Play (pitch, milliseconds) notes, so you can drop without looking at the screen."""
    try:
        import winsound
        for pitch, ms in notes:
            winsound.Beep(pitch, ms)
    except (ImportError, RuntimeError):
        print("\a", end="", flush=True)


BAUD = 115200
ESPRESSIF_USB_VID = 0x303A

# Both sensors are ADXL375s, which always measure +/-200 g.
RANGE_G = 200.0
WARN_FRACTION = 0.97     # warn at 97% of the range: 194 g

ZONES = ["front", "left", "right", "rear", "top"]
TARGET_PER_COMBO = 15    # good drops wanted for each height + zone (or use --target)
MAX_IMPACT_GAP_MS = 5    # more missing data than this at the impact = bad drop (training skips it)
# Hands-free mode: readings vary by up to 0.62 g while the helmet is held ready (first 115 drops).
STILL_SPREAD_G = 0.7     # varies less than this = held still
MOVED_G = 0.25           # average reading shifts more than this = picked up or turned
CAL_SECONDS = 2.0        # how long each calibration position is recorded
PRE_IMPACT_MS = 500      # kept from before the impact
POST_IMPACT_MS = 1500    # kept from after the impact
IMPACT_CHECK_BEFORE_MS = 30   # no data may be missing from 30 ms before the trigger...
IMPACT_CHECK_AFTER_MS = 50    # ...to 50 ms after it

PROJECT_DIR = Path(__file__).resolve().parent.parent
DATA_DIR = PROJECT_DIR / "data" / "200g"
DROPS_DIR = DATA_DIR / "drops"
CAL_DIR = DATA_DIR / "calibrations"
LOG_FILE = DATA_DIR / "drop_log.csv"

DROP_COLUMNS = [
    "timestamp_ms",
    "ext_fwd_g", "ext_left_g", "ext_up_g", "ext_mag_g",
    "int_fwd_g", "int_left_g", "int_up_g", "int_mag_g",
]
LOG_COLUMNS = [
    "file", "saved_at", "height_cm", "zone", "trial", "surface", "tilt_deg",
    "ext_peak_g", "int_peak_g",
    "ext_max_axis_g", "int_max_axis_g", "ext_clipped", "int_clipped",
    "ext_missing_pct", "int_missing_pct", "impact_gap_ms", "calibration", "note",
]

if os.name == "nt":
    os.system("")  # turns on colours in the Windows terminal
RED, YELLOW, GREEN, BOLD, DIM, RESET = (
    "\033[91m", "\033[93m", "\033[92m", "\033[1m", "\033[2m", "\033[0m")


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
        self.int = {}   # same, for the inside sensor
        self.warned = set()
        self.status = None
        self.status_time = 0.0
        self.conflict = (0, 0)   # 1 = two boards both claim to be (outside, inside)
        self.alive = True
        # Impact-triggered recording
        self.armed = False
        self.trigger_g = 3.0
        self.cal = None          # used to spot impacts; saved samples stay raw until build_drop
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
            if parts[0] in ("E", "I") and len(parts) == 5:
                if self.recording or self.armed:
                    outside = parts[0] == "E"
                    ms = int(parts[1])
                    v = tuple(map(float, parts[2:5]))
                    if self.recording:
                        (self.ext if outside else self.int)[ms] = v
                    if self.armed:
                        self._buffer("ext" if outside else "int", ms, v)
                    self._clip_check("OUTSIDE" if outside else "INSIDE", max(abs(a) for a in v))
            elif parts[0] == "#CONFLICT" and len(parts) == 3:
                self.conflict = (int(parts[1]), int(parts[2]))
            elif parts[0] == "#STATUS" and len(parts) == 6:
                self.status = tuple(int(p) for p in parts[1:])
                self.status_time = time.time()
        except ValueError:
            pass  # a half-received line; skip it

    def _clip_check(self, name, value):
        """Real-time warning the moment a reading reaches the top of the sensor's range."""
        if self.clip_warnings and value >= WARN_FRACTION * RANGE_G and name not in self.warned:
            self.warned.add(name)
            print(f"{RED}{BOLD}  !! CLIPPING: {name} sensor hit {value:.1f} g "
                  f"(max {RANGE_G:g}). The real peak was probably higher.{RESET}")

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
    def _buffer(self, sensor, ms, v):
        buf = self.ext_buf if sensor == "ext" else self.int_buf
        buf.append((ms, v))
        if self.trigger_ms is None:
            # Not triggered yet: keep only the last PRE_IMPACT_MS, and watch for an impact.
            while buf and buf[0][0] < ms - PRE_IMPACT_MS - 100:
                buf.popleft()
            # Raw readings can be several g off zero, so correct them before judging.
            mag = magnitude(calibration.accel_to_helmet(v, self.cal[sensor]) if self.cal else v)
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

    def problem(self):
        """What is stopping a recording right now, or None if everything is ready."""
        if not self.alive:
            return "Receiver disconnected. Check its USB cable, then restart."
        if self.status is None or time.time() - self.status_time > 3:
            return "Receiver not responding. Unplug it, plug it back in, then restart."
        for name, conflict in zip(("OUTSIDE", "INSIDE"), self.conflict):
            if conflict:
                return (f"Both sensor boards have the {name} program. "
                        f"Upload the other program to one of them (python helmet.py, option 6).")
        missing = [name for name, hz in zip(("OUTSIDE", "INSIDE"), self.status) if hz == 0]
        if missing:
            return f"No data from the {' and '.join(missing)} sensor. Check its power and wiring."
        return None

    def status_text(self):
        problem = self.problem()
        if problem:
            return f"{RED}NOT READY: {problem}{RESET}"
        return f"{GREEN}READY{RESET}   outside {self.status[0]}/s   inside {self.status[1]}/s"


# --------------------------------------------------------------------------
# Calibration
# --------------------------------------------------------------------------
def run_calibration(rx):
    heading("Calibration (about 1 minute)")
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
    def axis_max(data):
        return max((max(abs(a) for a in v) for v in data.values()), default=0.0)

    ext_axis, int_axis = axis_max(ext_raw), axis_max(int_raw)

    ext = {ms: calibration.accel_to_helmet(v, cal["ext"]) for ms, v in ext_raw.items()}
    intd = {ms: calibration.accel_to_helmet(v, cal["int"]) for ms, v in int_raw.items()}

    rows = []
    for ms in all_ms:
        row = [ms - t0]
        for v in (ext.get(ms), intd.get(ms)):
            row += [*(round(a, 3) for a in v), round(magnitude(v), 3)] if v else [""] * 4
        rows.append(row)

    def peak(data):
        if not data:
            return 0.0, 0
        ms = max(data, key=lambda k: magnitude(data[k]))
        return magnitude(data[ms]), ms - t0

    ext_peak, ext_peak_t = peak(ext)
    int_peak, int_peak_t = peak(intd)
    span = all_ms[-1] - all_ms[0] + 1

    stats = {
        "ext_peak_g": round(ext_peak, 2),
        "ext_peak_t": ext_peak_t,
        "int_peak_g": round(int_peak, 2),
        "int_peak_t": int_peak_t,
        "ext_max_axis_g": round(ext_axis, 2),
        "int_max_axis_g": round(int_axis, 2),
        "ext_clipped": ext_axis >= WARN_FRACTION * RANGE_G,
        "int_clipped": int_axis >= WARN_FRACTION * RANGE_G,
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


def drop_problems(stats):
    """Why the training script would skip this drop. Empty list = good drop."""
    problems = [f"{name} sensor clipped (went past {RANGE_G:g} g)"
                for key, name in [("ext_clipped", "outside"), ("int_clipped", "inside")] if stats[key]]
    if stats["impact_gap_ms"] > MAX_IMPACT_GAP_MS:
        problems.append(f"{stats['impact_gap_ms']} ms of data missing right at the impact")
    return problems


def print_summary(stats):
    problems = drop_problems(stats)
    if problems:
        print(f"\n  {RED}{BOLD}BAD DROP - redo it{RESET}{RED}  ({'; '.join(problems)}){RESET}")
    else:
        print(f"\n  {GREEN}{BOLD}GOOD DROP{RESET}")
    for name, p in [("Outside (shell)", "ext"), ("Inside (head)", "int")]:
        pct = 100 * stats[f"{p}_max_axis_g"] / RANGE_G
        colour = RED if pct >= 97 else YELLOW if pct >= 80 else GREEN
        print(f"    {name:16s} peak {BOLD}{stats[f'{p}_peak_g']:6.2f} g{RESET}   "
              f"{colour}{pct:3.0f}% of sensor limit{RESET}   "
              f"data received {100 - stats[f'{p}_missing_pct']:.1f}%")
        if stats[f"{p}_missing_pct"] > 5:
            print(f"    {YELLOW}! Missing a lot of samples - check that board's battery and distance.{RESET}")


def file_name(height, zone, trial):
    return f"{height}cm_{zone}_trial{trial:02d}.csv"


def read_log():
    if not LOG_FILE.exists():
        return []
    with open(LOG_FILE, newline="") as f:
        return list(csv.DictReader(f))


def count_good(log):
    """{(height, zone): number of drops the training script can use}"""
    counts = {}
    for r in log:
        good = (r["ext_clipped"] == "no" and r["int_clipped"] == "no"
                and float(r["impact_gap_ms"]) <= MAX_IMPACT_GAP_MS)
        key = (int(r["height_cm"]), r["zone"])
        counts[key] = counts.get(key, 0) + good
    return counts


def print_progress(target, current=None):
    """Table of good drops: one row per height, one column per zone."""
    log = read_log()
    counts = count_good(log)
    heights = sorted({h for h, _ in counts} | ({current[0]} if current else set()))
    heading("Progress (good drops)")
    if not heights:
        print("  No drops recorded yet.")
        return
    print("  " + " " * 8 + "".join(f"{z:>9s}" for z in ZONES))
    for h in heights:
        row = f"  {f'{h} cm':8s}"
        for z in ZONES:
            n = counts.get((h, z), 0)
            colour = GREEN if n >= target else YELLOW if n else DIM
            row += f"{colour}{BOLD if current == (h, z) else ''}{f'{n}/{target}':>9s}{RESET}"
        print(row)
    good = sum(counts.values())
    print(f"  {good} good drops, {len(log) - good} bad ones (bad ones are skipped in training)")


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

    row = [
        name, datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        setup["height"], setup["zone"], trial, setup["surface"], setup["tilt"],
        stats["ext_peak_g"], stats["int_peak_g"], stats["ext_max_axis_g"], stats["int_max_axis_g"],
        "YES" if stats["ext_clipped"] else "no", "YES" if stats["int_clipped"] else "no",
        stats["ext_missing_pct"], stats["int_missing_pct"], stats["impact_gap_ms"], cal_path.name, note,
    ]
    while True:
        try:
            new_log = not LOG_FILE.exists()
            with open(LOG_FILE, "a", newline="") as f:
                w = csv.writer(f)
                if new_log:
                    w.writerow(LOG_COLUMNS)
                w.writerow(row)
            break
        except PermissionError:   # Excel locks the file while it is open
            input(f"  {RED}Can't write {LOG_FILE.name} - is it open in Excel? "
                  f"Close it, then press Enter...{RESET}")
    return name


def delete_drop(name):
    """Remove the newest drop (its file and its log line). Returns False if that isn't possible."""
    lines = LOG_FILE.read_bytes().splitlines(keepends=True)
    if not lines[-1].startswith(name.encode() + b","):
        return False
    try:
        LOG_FILE.write_bytes(b"".join(lines[:-1]))
    except PermissionError:
        return False
    (DROPS_DIR / name).unlink()
    return True


# --------------------------------------------------------------------------
# Questions for the user
# --------------------------------------------------------------------------
def heading(text):
    print(f"\n{BOLD}--- {text} {'-' * max(3, 60 - len(text))}{RESET}")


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
# Screens
# --------------------------------------------------------------------------
def check_sensors(rx):
    """Live readings, so you can see both sensors work and which one is which."""
    heading("Sensor check")
    cal, _ = calibration.load_latest(CAL_DIR)
    print("  Sitting still, both should read about 1 g." if cal else
          f"  {YELLOW}Not calibrated yet, so these can be a few g off. That's normal.{RESET}")
    print(f"  {BOLD}Tap the SHELL:{RESET} the OUTSIDE peak should jump the most. If INSIDE jumps instead,")
    print("  the two boards are swapped - upload the programs again (python helmet.py, option 6).")
    print(f"  {DIM}Press any key to stop.{RESET}\n" if msvcrt else f"  {DIM}Press Ctrl+C to stop.{RESET}\n")
    rx.clip_warnings = False
    flush_keys()
    try:
        while rx.alive and not key_pressed():
            ext, intd = rx.capture(0.5)
            text = "   "
            for name, key, data in [("OUTSIDE", "ext", ext), ("INSIDE", "int", intd)]:
                values = [calibration.accel_to_helmet(v, cal[key]) if cal else v for v in data.values()]
                mags = [magnitude(v) for v in values]
                text += (f"{name}: now {magnitude(map(calibration.mean, zip(*values))):5.2f} g, peak {max(mags):5.1f} g      " if mags
                         else f"{RED}{name}: NO DATA{RESET}      ")
            print("\r\033[K" + text, end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        rx.clip_warnings = True
    print(f"\n  {rx.status_text()}")


def ask_setup():
    """Offer to carry on from the last saved drop, so nothing needs retyping."""
    log = read_log()
    if log:
        r = log[-1]
        tilt = float(r["tilt_deg"])
        last = {"height": int(r["height_cm"]), "zone": r["zone"], "surface": r["surface"],
                "tilt": int(tilt) if tilt.is_integer() else tilt}
        heading("Drop setup")
        print(f"  Last time: {last['height']} cm, {last['zone']}, {last['surface']}, tilt {last['tilt']} deg")
        if input("  Enter = carry on with that   n = new setup\n> ").strip().lower() != "n":
            return last
    else:
        heading("Drop setup")
    print("  Keep surface and tilt the SAME for every trial in a zone.")
    return {"height": ask_height(), "zone": ask_zone(), "surface": ask_surface(), "tilt": ask_tilt()}


def next_zone(setup, target):
    """The next zone at this height that still needs drops, or None if the height is finished."""
    counts = count_good(read_log())
    start = ZONES.index(setup["zone"])
    for z in ZONES[start + 1:] + ZONES[:start]:
        if counts.get((setup["height"], z), 0) < target:
            return z
    return None


def record_one(rx, setup, trial, cal, cal_path, args):
    """Arm, wait for the hit, show the result, save it. Returns True if a drop was saved."""
    problem = rx.problem()
    if problem:
        print(f"  {RED}Can't record yet: {problem}{RESET}")
        return False
    flush_keys()
    rx.arm(args.trigger)
    print(f"\n  {GREEN}{BOLD}ARMED - drop when ready.{RESET}  (any key = cancel)")
    try:
        result = rx.wait_for_impact(args.timeout, cancel_check=key_pressed)
    except KeyboardInterrupt:
        result = "cancelled"
    if result == "cancelled":
        rx.disarm()
        print(f"  {YELLOW}Cancelled.{RESET}")
        return False
    if result is None:
        print(f"  {YELLOW}No impact detected after {args.timeout:g} s - cancelled.{RESET}")
        return False
    rows, stats = build_drop(*result, cal)
    if not rows:
        print(f"  {RED}No data arrived. Are both sensor boards powered on?{RESET}")
        return False
    print_summary(stats)

    flush_keys()
    answer = input("\n  Enter = save   n = throw away   (or type a note to save with it)\n> ").strip()
    if answer.lower() == "n":
        print(f"  {YELLOW}Thrown away. Trial {trial} will be repeated.{RESET}")
        return False
    name = save_drop(rows, stats, setup, trial, cal_path, answer)
    print(f"  {GREEN}Saved {name}{RESET}")
    return True


def wobble(data):
    """How much the g reading varies, using 10 ms averages so sensor noise doesn't count."""
    mags = [magnitude(v) for v in data.values()]
    means = [calibration.mean(mags[n:n + 10]) for n in range(0, len(mags) - 9, 10)]
    return max(means) - min(means)


def wait_until_held(rx, need_move, on_key):
    """Wait until the helmet has been picked up (if need_move) and is then held still, so that
    handling it isn't mistaken for a hit. Returns False if on_key() says to stop."""
    rest, moved, still = None, not need_move, 0
    rx.clip_warnings = False
    try:
        while rx.alive:
            ext, intd = rx.capture(0.25)
            if on_key():
                return False
            if rx.problem():
                return True   # the caller reports it
            if len(ext) < 50 or len(intd) < 50:
                still = 0
                continue
            spread = max(wobble(d) for d in (ext, intd))
            if spread > STILL_SPREAD_G:
                moved, still = True, 0
                continue
            now = [calibration.mean([v[k] for v in d.values()]) for d in (ext, intd) for k in range(3)]
            if rest is None:
                rest = now
            if max(abs(a - b) for a, b in zip(now, rest)) > MOVED_G:
                moved = True
            still += 1
            if moved and still >= 3:
                return True
    finally:
        rx.clip_warnings = True
    return False


def record_hands_free(rx, setup, cal, cal_path, args):
    """Drop after drop with no key presses: beep = ready, good drops save themselves."""
    combo = (setup["height"], setup["zone"])
    start_good = count_good(read_log()).get(combo, 0)
    saved = []   # drops saved in this run, so u can undo them

    def on_key():
        """True = stop. u = delete the last drop and keep going."""
        key = read_key()
        if key == "u":
            if saved and delete_drop(saved[-1]):
                print(f"  {YELLOW}Deleted {saved.pop()}.{RESET}")
            else:
                print(f"  {YELLOW}Nothing deleted (no drop to undo, or the log is open in Excel).{RESET}")
            return False
        return bool(key)

    heading(f"HANDS-FREE: {setup['height']} cm | {setup['zone'].upper()}")
    print("  1. Hold the helmet still at the drop height until you hear the HIGH BEEP.")
    print("  2. Drop it. Two rising beeps = saved. One low beep = bad drop, not saved.")
    print("  3. Pick it up and do it again.")
    print(f"  {BOLD}u = delete the last drop   any other key = stop{RESET}" if msvcrt
          else f"  {BOLD}Ctrl+C = stop{RESET}")
    flush_keys()
    need_move = False
    try:
        while rx.alive:
            print(f"\n  {DIM}Hold it still at the drop height...{RESET}")
            if not wait_until_held(rx, need_move, on_key):
                break
            problem = rx.problem()
            if problem:
                beep((300, 600))
                print(f"  {RED}Stopped: {problem}{RESET}")
                break
            rx.arm(args.trigger)
            time.sleep(PRE_IMPACT_MS / 1000 + 0.1)   # fill the before-impact part first
            if rx.trigger_ms is not None:            # bumped before the beep
                rx.disarm()
                continue
            beep((1500, 200))
            print(f"  {GREEN}{BOLD}DROP!{RESET}")
            result = rx.wait_for_impact(args.timeout, cancel_check=on_key)
            if result == "cancelled":
                break
            if result is None:
                need_move = False
                continue
            need_move = True
            rows, stats = build_drop(*result, cal)
            print_summary(stats)
            if drop_problems(stats):
                beep((300, 500))
                print(f"  {YELLOW}Not saved.{RESET}")
                continue
            saved.append(save_drop(rows, stats, setup, next_trial(*combo), cal_path, ""))
            good = count_good(read_log()).get(combo, 0)
            beep((1000, 100), (1500, 100))
            print(f"  {GREEN}Saved {saved[-1]}{RESET}   {BOLD}{good}/{args.target}{RESET}")
            if start_good < args.target <= good:
                beep((1000, 150), (1300, 150), (1600, 400))
                print(f"\n  {GREEN}{BOLD}{setup['zone'].upper()} at {setup['height']} cm is done!{RESET}"
                      "  Press n for the next zone, then a to carry on.")
                break
    except KeyboardInterrupt:
        pass
    finally:
        rx.disarm()
        rx.stop_recording()
    print(f"\n  Hands-free stopped. {len(saved)} drops saved.")


def record_drops(rx, args):
    cal, cal_path = choose_calibration(rx)
    rx.cal = cal
    setup = ask_setup()
    print_progress(args.target, (setup["height"], setup["zone"]))

    while rx.alive:
        trial = next_trial(setup["height"], setup["zone"])
        good = count_good(read_log()).get((setup["height"], setup["zone"]), 0)
        filled = min(20, 20 * good // args.target)
        flush_keys()
        heading(f"{setup['height']} cm | {setup['zone'].upper()} | trial {trial}")
        print(f"  {rx.status_text()}")
        print(f"  Good drops [{GREEN}{'#' * filled}{RESET}{'.' * (20 - filled)}] {good}/{args.target}"
              f"     {DIM}{setup['surface']}, tilt {setup['tilt']} deg{RESET}")
        print(f"\n  {BOLD}a = HANDS-FREE (drop over and over)     Enter = record one drop{RESET}")
        print("  z = zone     h = height        s = surface/tilt    n = next unfinished zone")
        print("  p = progress t = test sensors  c = calibrate       q = quit")
        cmd = input("> ").strip().lower()
        if cmd == "":
            if record_one(rx, setup, trial, cal, cal_path, args):
                now = count_good(read_log()).get((setup["height"], setup["zone"]), 0)
                if good < args.target <= now:
                    print(f"\n  {GREEN}{BOLD}{setup['zone'].upper()} at {setup['height']} cm is done!{RESET}"
                          "  Press n for the next zone.")
        elif cmd == "a":
            record_hands_free(rx, setup, cal, cal_path, args)
        elif cmd == "q":
            break
        elif cmd == "h":
            setup["height"] = ask_height(setup["height"])
        elif cmd == "z":
            setup["zone"] = ask_zone(setup["zone"])
        elif cmd == "s":
            setup["surface"] = ask_surface(setup["surface"])
            setup["tilt"] = ask_tilt(setup["tilt"])
        elif cmd == "n":
            zone = next_zone(setup, args.target)
            if zone:
                setup["zone"] = zone
            else:
                print(f"  {GREEN}No other zone needs drops at {setup['height']} cm. Press h to change height.{RESET}")
        elif cmd == "p":
            print_progress(args.target, (setup["height"], setup["zone"]))
        elif cmd == "t":
            check_sensors(rx)
        elif cmd == "c":
            new_cal, new_path = run_calibration(rx)
            if new_cal:
                cal, cal_path = new_cal, new_path
                rx.cal = cal
        else:
            print(f"  {YELLOW}'{cmd}' isn't one of the options.{RESET}")
    print(f"\nYour drops are in {DROPS_DIR}")


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def positive_int(text):
    n = int(text)
    if n < 1:
        raise argparse.ArgumentTypeError("must be 1 or more")
    return n


def main():
    parser = argparse.ArgumentParser(description="Record helmet drop tests.")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="show live sensor readings, record nothing")
    mode.add_argument("--calibrate", action="store_true", help="calibrate, then stop")
    mode.add_argument("--progress", action="store_true", help="show how many drops are done, then stop")
    parser.add_argument("--port", help="receiver COM port, e.g. COM7 (found automatically if left out)")
    parser.add_argument("--target", type=positive_int, default=TARGET_PER_COMBO,
                        help=f"good drops wanted per height and zone (default {TARGET_PER_COMBO})")
    parser.add_argument("--trigger", type=float, default=3.0,
                        help="how hard a hit (in g, above normal gravity) counts as the impact (default 3)")
    parser.add_argument("--timeout", type=float, default=180,
                        help="seconds to wait for an impact before giving up (default 180)")
    args = parser.parse_args()

    if args.progress:
        print_progress(args.target)
        return

    port = args.port or find_receiver_port()
    try:
        rx = ReceiverLink(port)
    except serial.SerialException:
        sys.exit(f"{RED}Can't open {port}. Close any other program using it (Serial Monitor?) "
                 f"and check the cable.{RESET}")
    print(f"Receiver on {port}")
    end = time.time() + 4
    while rx.problem() and time.time() < end:
        time.sleep(0.1)
    print(rx.status_text())

    try:
        if args.check:
            check_sensors(rx)
        elif args.calibrate:
            run_calibration(rx)
        else:
            record_drops(rx, args)
    finally:
        rx.alive = False


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.")
