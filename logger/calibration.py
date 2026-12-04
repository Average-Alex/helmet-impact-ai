"""
Six-position calibration for both helmet sensors.

The idea: when a sensor sits still, the only thing it feels is gravity, which is exactly
1 g pointing UP (an accelerometer at rest reads +1 g on whichever axis points up).
So we put the helmet in 6 positions - each of its 3 directions pointing up, then down.

From those 6 still readings we work out, for EACH sensor:
  1. Axis map - which sensor axis (+X, +Y, +Z) points forward, left and up in the helmet.
                Found automatically, so nobody has to guess from the tiny arrows on the board.
  2. Offset   - how far each axis reads from true zero (a "zero error").
  3. Gain     - how far each axis's +1 g / -1 g readings are from exactly 2 g apart
                (a "scale error").
and for the internal gyroscope:
  4. Gyro bias - what it reads when not rotating at all (should be 0 deg/s).

Helmet directions use a right-handed frame:
  fwd  = towards the face          roll  = rotation about fwd  (positive: right side drops)
  left = towards the left ear      pitch = rotation about left (positive: nose drops)
  up   = towards the crown         yaw   = rotation about up   (positive: nose turns left)
"""

import datetime
import json
import math
from pathlib import Path

HELMET_AXES = ["fwd", "left", "up"]
HELMET_WORDS = {"fwd": "forward", "left": "left", "up": "up"}
SENSOR_AXES = ["X", "Y", "Z"]

# (key, what to do, helmet axis tested, what that axis should read in g)
POSES = [
    ("upright",     "UPRIGHT: crown pointing UP, the way it sits on a head",  "up",   +1),
    ("upside_down", "UPSIDE DOWN: crown pointing at the floor",               "up",   -1),
    ("front_down",  "FRONT DOWN: forehead pointing at the floor",             "fwd",  -1),
    ("rear_down",   "BACK DOWN: back of the helmet pointing at the floor",    "fwd",  +1),
    ("left_down",   "LEFT SIDE DOWN: left ear side resting on the floor",     "left", -1),
    ("right_down",  "RIGHT SIDE DOWN: right ear side resting on the floor",   "left", +1),
]

MIN_ALIGNMENT = 0.94  # cos(20 deg): sensor axis must be within ~20 deg of a helmet direction


def mean(values):
    return sum(values) / len(values)


def std(values):
    m = mean(values)
    return math.sqrt(sum((v - m) ** 2 for v in values) / len(values))


def summarize_pose(ext, intd):
    """Average a still recording. Returns (means, problem or None)."""
    if len(ext) < 500 or len(intd) < 500:
        return None, "Not enough data from both sensors. Are both sensor boards powered?"
    e = [ext[k] for k in sorted(ext)]
    i = [intd[k] for k in sorted(intd)]
    ext_mag = [math.sqrt(x * x + y * y + z * z) for x, y, z in e]
    int_mag = [math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2) for v in i]

    # The KX134 jitters about +/-0.045 g even when perfectly still (normal for a 64 g sensor).
    # Averaging each 50 ms block cancels that random jitter, while a real wobble still shows.
    def block_means(values, size=50):
        return [mean(values[n:n + size]) for n in range(0, len(values) - size + 1, size)]

    gyro_spread = max(std(block_means([v[k] for v in i])) for k in range(3, 6))
    if std(block_means(ext_mag)) > 0.02 or std(block_means(int_mag)) > 0.02 or gyro_spread > 2:
        return None, "The helmet moved. Prop it up so it can't wobble, then try again."
    if not (0.85 < mean(ext_mag) < 1.15 and 0.85 < mean(int_mag) < 1.15):
        return None, "Readings don't look like 1 g of gravity. Is the helmet sitting still on something solid?"
    means = {
        "ext": [mean([v[k] for v in e]) for k in range(3)],
        "int": [mean([v[k] for v in i]) for k in range(3)],
        "gyro": [mean([v[k] for v in i]) for k in range(3, 6)],
    }
    return means, None


def _det3(m):
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def solve_sensor(pose_means, sensor):
    """Work out axis map, offset and gain for one sensor ('ext' or 'int')."""
    cal = {"index": [0, 0, 0], "sign": [1, 1, 1], "offset": [0.0] * 3, "gain": [1.0] * 3,
           "alignment_pct": [0.0] * 3, "problems": []}
    for k, h in enumerate(HELMET_AXES):
        plus = next(key for key, _, ax, s in POSES if ax == h and s == +1)
        minus = next(key for key, _, ax, s in POSES if ax == h and s == -1)
        p, m = pose_means[plus][sensor], pose_means[minus][sensor]
        d = [p[i] - m[i] for i in range(3)]              # ~2 g along the matching sensor axis
        idx = max(range(3), key=lambda i: abs(d[i]))
        length = math.sqrt(sum(v * v for v in d)) or 1.0
        align = abs(d[idx]) / length
        cal["index"][k] = idx
        cal["sign"][k] = 1 if d[idx] > 0 else -1
        cal["offset"][idx] = (p[idx] + m[idx]) / 2
        cal["gain"][idx] = 2.0 / abs(d[idx]) if d[idx] else 1.0
        cal["alignment_pct"][k] = round(100 * align, 1)
        if align < MIN_ALIGNMENT:
            tilt = math.degrees(math.acos(min(1.0, align)))
            cal["problems"].append(f"sensor is tilted about {tilt:.0f} deg away from the helmet's "
                                   f"{HELMET_WORDS[h]} direction - mount it square to the helmet")
        if not 1.7 < abs(d[idx]) < 2.3:
            cal["problems"].append(f"{HELMET_WORDS[h]} positions gave {abs(d[idx]):.2f} g apart "
                                   f"(should be 2 g) - check those two positions")

    if len(set(cal["index"])) < 3:
        cal["problems"].append("two helmet directions matched the same sensor axis - "
                               "a position was probably repeated or skipped")
    else:
        rows = []
        for k in range(3):
            row = [0, 0, 0]
            row[cal["index"][k]] = cal["sign"][k]
            rows.append(row)
        if _det3(rows) < 0:
            cal["problems"].append("the axes come out mirror-image - left and right (or front and back) "
                                   "positions were probably swapped")

    cal["axis_map"] = {
        h: f"{'+' if cal['sign'][k] > 0 else '-'}{SENSOR_AXES[cal['index'][k]]}"
        for k, h in enumerate(HELMET_AXES)
    }
    return cal


def solve(pose_means):
    ext = solve_sensor(pose_means, "ext")
    intl = solve_sensor(pose_means, "int")
    intl["gyro_bias"] = [mean([pm["gyro"][k] for pm in pose_means.values()]) for k in range(3)]
    return {
        "created": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "ext": ext,
        "int": intl,
        "pose_means": pose_means,
    }


def describe(cal):
    """Human-readable lines, e.g. '+X points forward, -Y points left, +Z points up'."""
    lines = []
    for sensor, name in [("ext", "External KX134"), ("int", "Internal LSM6DSO")]:
        c = cal[sensor]
        axes = ", ".join(f"{c['axis_map'][h]} points {HELMET_WORDS[h]}" for h in HELMET_AXES)
        lines.append(f"{name:17s} {axes}   (alignment {min(c['alignment_pct']):.0f}%)")
    b = cal["int"]["gyro_bias"]
    lines.append(f"{'Gyro bias':17s} {b[0]:+.2f}, {b[1]:+.2f}, {b[2]:+.2f} deg/s (now subtracted)")
    return lines


# ---------------- applying a calibration ----------------
def accel_to_helmet(raw, c):
    """Raw sensor (x, y, z) in g -> corrected (fwd, left, up) in g."""
    return tuple(c["sign"][k] * (raw[i] - c["offset"][i]) * c["gain"][i]
                 for k, i in enumerate(c["index"]))


def gyro_to_helmet(raw, c):
    """Raw gyro (x, y, z) in deg/s -> (roll, pitch, yaw) in deg/s with bias removed."""
    return tuple(c["sign"][k] * (raw[i] - c["gyro_bias"][i]) for k, i in enumerate(c["index"]))


# ---------------- saving / loading ----------------
def save(cal, folder: Path):
    folder.mkdir(parents=True, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    path = folder / f"cal_{stamp}.json"
    path.write_text(json.dumps(cal, indent=2))
    return path


def load_latest(folder: Path):
    files = sorted(folder.glob("cal_*.json")) if folder.exists() else []
    if not files:
        return None, None
    return json.loads(files[-1].read_text()), files[-1]
