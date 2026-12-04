# Helmet Impact Sensor

Can a sensor on the **outside** of a helmet predict what the **head inside** feels during an impact?

Two ESP32-C3 boards measure the same impact on the helmet shell and on a weighted headform,
a third board receives both wirelessly, and a machine-learning model learns to predict the
head's peak g-force and rotation from the shell's waveform alone.

## Hardware

| Board | Program | Sensor | Range |
|---|---|---|---|
| ESP32-C3 SuperMini | `sender` | SparkFun KX134 (external, on the shell) | ±64 g |
| ESP32-C3 SuperMini | `sender` | LSM6DSO (internal, on the headform) | ±16 g, ±2000 °/s |
| ESP32-C3 SuperMini | `receiver` | none - plugged into the laptop | - |

Sensor wiring (Qwiic): red → 3V3, black → GND, blue (SDA) → GPIO 8, yellow (SCL) → GPIO 9.

## Project layout

```
platformio.ini            three firmware environments: sender, receiver, scanner
src/sender.cpp            reads the sensor at 1000 Hz, sends over ESP-NOW (runs on both sensor boards)
src/receiver.cpp          clock sync + receives both sensors + streams to USB
src/scanner.cpp           I2C scanner for checking wiring
include/packets.h         shared packet format and unit conversions
logger/helmet_logger.py   impact-triggered drop recorder (calibration, clipping and data-gap checks)
logger/calibration.py     6-position calibration + automatic sensor-axis detection
analysis/phase2_ml.py     features, models, cross-validation and poster charts
analysis/results/         scores, predictions, charts and trained models
data/drops/               one CSV per drop (1000 Hz, calibrated, helmet directions)
data/drop_log.csv         one row per drop: setup, peaks, clipping flags, data gaps
```

## How to run

```
# firmware (PlatformIO)
pio run -e sender -t upload      # each sensor board
pio run -e receiver -t upload    # the laptop board

# record drops (receiver plugged in, sensor boards powered)
python logger/helmet_logger.py

# train and evaluate the models, draw the charts
pip install pyserial pandas scikit-learn matplotlib joblib
python analysis/phase2_ml.py
```

## Dataset

3 heights (4, 7, 10 cm) × 5 zones (front, left, right, rear, top) × 7 trials, hand-released onto a
yoga mat. 115 drops recorded, 106 clean (no clipping, no data gap at the impact).

## Results (5-fold cross-validation, repeated 10×)

| Predicting | Method | Error (RMSE) | R² |
|---|---|---|---|
| Head g-force | Trusting the shell reading | 6.7 g | −2.93 |
| Head g-force | Random forest | 1.9 g | 0.63 |
| Head rotation | Ridge regression | 45 °/s | 0.74 |

## Limitations

- The internal sensor's ±16 g limit kept drops to 10 cm or less; the hardest 10 cm hits clipped and were excluded.
- Drops were hand-released and partly guided, not true free falls, so impact speed varied between trials.
- One helmet, one surface, homemade headform.
