# Helmet Impact Sensor

Can a sensor on the **outside** of a helmet predict what the **head inside** feels during an impact?

Two ESP32-C3 boards measure the same impact on the helmet shell and on a weighted headform,
a third board receives both wirelessly, and a machine-learning model learns to predict the
head's peak g-force from the shell's waveform alone.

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

## First dataset (±16 g inside sensor)

3 heights (4, 7, 10 cm) × 5 zones (front, left, right, rear, top) × 7 trials, hand-released onto a
yoga mat. 115 drops recorded, 106 clean (no clipping, no data gap at the impact).

## First results (5-fold cross-validation, repeated 10×)

| Predicting | Method | Error (RMSE) | R² |
|---|---|---|---|
| Head g-force | Trusting the shell reading | 6.7 g | −2.93 |
| Head g-force | Random forest | 1.9 g | 0.63 |
| Head rotation | Ridge regression | 45 °/s | 0.74 |

## Limitations

- First dataset: the inside sensor's ±16 g limit kept drops to 10 cm or less; the hardest 10 cm hits clipped and were excluded.
- New setup: the ADXL375 has no gyroscope, so head rotation can't be measured or predicted from new drops.
- The ADXL375 reads in 0.049 g steps and is noisier than the first sensors, so very gentle hits are measured less precisely.
- Drops were hand-released and partly guided, not true free falls, so impact speed varied between trials.
- One helmet, one surface, homemade headform.
