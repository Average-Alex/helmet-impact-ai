# Helmet Impact Sensor

Can a sensor on the **outside** of a helmet predict what the **head inside** feels during an impact?

Two ESP32-C3 boards measure the same impact on the helmet shell and on a weighted headform,
a third board receives both wirelessly, and a machine-learning model learns to predict the
head's peak g-force from the shell's waveform alone.

## Start here: all the code

This repository holds the whole project: the sensor code and the AI code.

```
outside sensor ─┐
                ├─ wireless ─> receiver board ─ USB ─> recorder ─> drop files ─> AI training ─> predicted head g
inside sensor  ─┘
```

**1. Sensor code** (C++, runs on the three ESP32-C3 boards)

| File | What it does | Key parts |
|---|---|---|
| [src/sender.cpp](src/sender.cpp) | Reads the ±200 g sensor and sends the readings wirelessly | [sensor setup](src/sender.cpp#L93), [taking a sample](src/sender.cpp#L201), [sending](src/sender.cpp#L194) |
| [src/receiver.cpp](src/receiver.cpp) | Keeps both boards on the same clock, passes the readings to the computer | [clock beacon](src/receiver.cpp#L57), [handling a packet](src/receiver.cpp#L78) |
| [include/packets.h](include/packets.h) | The message format the boards share | |

**2. Recording code** (Python, runs on the computer)

| File | What it does | Key parts |
|---|---|---|
| [logger/helmet_logger.py](logger/helmet_logger.py) | Detects each drop, checks it and saves it | [building a drop](logger/helmet_logger.py#L386), [quality checks](logger/helmet_logger.py#L446) |
| [logger/calibration.py](logger/calibration.py) | Corrects both sensors using gravity | [solving the calibration](logger/calibration.py#L81) |

**3. AI code** (Python, scikit-learn)

| File | What it does | Key parts |
|---|---|---|
| [analysis/phase2_ml.py](analysis/phase2_ml.py) | Turns each outside waveform into features, trains the models and tests them | [features](analysis/phase2_ml.py#L92), [models](analysis/phase2_ml.py#L186), [testing](analysis/phase2_ml.py#L201) |

The [drop data](data/200g), [charts](analysis/results_200g/charts) and [trained model](analysis/results_200g/models) are here too.
[helmet.py](helmet.py) is the menu that runs everything.

## Hardware

| Board | Program | Sensor | Range |
|---|---|---|---|
| ESP32-C3 SuperMini | `sender_outside` | ADXL375 (outside, on the shell) | ±200 g |
| ESP32-C3 SuperMini | `sender_inside` | ADXL375 (inside, on the headform) | ±200 g |
| ESP32-C3 SuperMini | `receiver` | none - plugged into the laptop | - |

Sensor wiring (Qwiic): red → 3V3, black → GND, blue (SDA) → GPIO 8, yellow (SCL) → GPIO 9.

The two sensors are identical, so the uploaded program decides which board is which. Label the boards.

## How to run

```
python -m pip install -r requirements.txt    # once
python helmet.py                             # menu: record, check, calibrate, train, upload
```

First time with new boards: option 6 (upload to all three boards), then 2 (check the sensors),
3 (calibrate), 1 (record drops), 5 (train the AI).

While recording, press `a` for hands-free mode: hold the helmet still, wait for the beep, drop, repeat.
Good drops save themselves; `u` deletes the last one.

Every menu option can also be run directly:

```
pio run -e sender_outside -t upload          # board on the shell
pio run -e sender_inside -t upload           # board on the headform
pio run -e receiver -t upload                # board plugged into the laptop

python logger/helmet_logger.py               # record drops (add --target 30 to change the goal)
python logger/helmet_logger.py --check       # live sensor readings
python logger/helmet_logger.py --calibrate
python logger/helmet_logger.py --progress

python analysis/phase2_ml.py                 # train on the new 200 g drops
python analysis/phase2_ml.py --data all      # new drops + the first 115
python analysis/phase2_ml.py --data old      # reproduce the results below
```

## Project layout

```
helmet.py                 main menu
platformio.ini            firmware environments: sender_outside, sender_inside, receiver, scanner
src/sender.cpp            reads the sensor at 1000 Hz, sends over ESP-NOW (runs on both sensor boards)
src/receiver.cpp          clock sync + receives both sensors + streams to USB
src/scanner.cpp           I2C scanner for checking wiring
include/packets.h         shared packet format and unit conversion
logger/helmet_logger.py   impact-triggered drop recorder (calibration, clipping and data-gap checks)
logger/calibration.py     6-position calibration + automatic sensor-axis detection
analysis/phase2_ml.py     features, models, cross-validation and poster charts
data/200g/                new drops, drop log and calibrations (both sensors ±200 g)
data/drops/, drop_log.csv the first 115 drops (inside sensor: LSM6DSO, ±16 g + gyroscope)
analysis/results_200g/    results from the new drops
analysis/results/         results from the first 115 drops
```

## Results

301 drops onto a yoga mat: 4 heights (15, 30, 45, 60 cm) x 5 zones (front, left, right, rear, top), about 15 each.
299 were usable (no clipping, no data gap at the impact). Scores use 5-fold cross-validation repeated 10 times,
so every drop is predicted by a model that never saw it.

| Predicting head g-force | Error (RMSE) | R² | Hits of 60 g or more: sorted correctly | Hard hits missed |
|---|---|---|---|---|
| Trusting the shell reading | 49 g | 0.42 | 85% | 41 |
| Linear (peak only) | 40 g | 0.61 | 88% | 17 |
| Ridge regression | 33 g | 0.73 | 90% | 9 |
| **Random forest** | **30 g** | **0.77** | **89%** | **15** |

60 g is an example cutoff for these tests, not a medical limit.

![Predicted and actual head g-force](analysis/results_200g/charts/2_predicted_vs_actual_head_g.png)

Every drop's actual and predicted value: `analysis/results_200g/predictions_head_g.csv`.

## Limitations

- This is a prototype. It does not detect concussions and has not been tested on people.
- One helmet, one surface, one homemade headform. Other helmets could give different results.
- The head often read higher than the shell, in very short spikes. Something hard was probably knocking inside the
  helmet, so this data does not show how much the helmet reduces an impact.
- The model separates hard hits from soft ones well, but not two drops from the same height and zone.
- Both sensors moved after the only calibration. The outside sensor was turned 180° early in the 60 cm drops, which gravity
  readings confirmed. The model uses only the size of each hit, so the turn does not affect it, but the left/right and
  up/down signs in the drop files are not reliable. Head g values may be somewhat off because of the calibration.
- The ADXL375 has no gyroscope, so head rotation is not measured in this dataset. It reads in 0.049 g steps and is
  noisier than the first sensors, so gentle hits are measured less precisely.

## First dataset (±16 g inside sensor)

3 heights (4, 7, 10 cm) × 5 zones (front, left, right, rear, top) × 7 trials, hand-released onto a
yoga mat. 115 drops recorded, 106 clean (no clipping, no data gap at the impact).

## First results (5-fold cross-validation, repeated 10×)

| Predicting | Method | Error (RMSE) | R² |
|---|---|---|---|
| Head g-force | Trusting the shell reading | 6.7 g | −2.93 |
| Head g-force | Random forest | 1.9 g | 0.63 |
| Head rotation | Ridge regression | 45 °/s | 0.74 |

The inside sensor's ±16 g limit kept these drops to 10 cm or less. They were partly guided by hand, not true free falls.
