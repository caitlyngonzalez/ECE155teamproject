# Team interface sheet: main ESP32 (E-assist bike)

Owner: Gladys. If you need a pin, an I2C address, or a change to a data format, tell Gladys first so code stays compatible.
Bluetooth packet details: `torque_node_interface.md`.

## 1. ESP32 pin map (ESP32-DevKitC-32E)

| GPIO | Direction | Connected to | Owner | Notes |
|---|---|---|---|---|
| 25 | out (DAC1) | MCP6002 +IN (pin 3) | Gladys | Throttle 0-3.3 V; 10 k pull-down |
| 34 | in (ADC1) | Throttle SIGNAL via 10 k / 20 k divider | Gladys | Brake sense; input-only pin |
| 21 | I2C SDA | INA260 (+ any I2C sensor) | shared | 3.3 V logic |
| 22 | I2C SCL | INA260 (+ any I2C sensor) | shared | 3.3 V logic |
| 33 | in, interrupt | Wheel Hall sensor / reed switch | Gladys | Pulls to GND; internal pull-up + external 10 k to 3.3 V |
| 27 | in | Mode button to GND | Gladys | Internal pull-up |
| 26 | out | Mode LED via 330 ohm | Gladys | Off / solid / blink = Off / Static / Dynamic |
| 5 | out | microSD CS | Gladys | Strapping pin; fine for CS |
| 18 | out | microSD SCK | Gladys | VSPI |
| 19 | in | microSD MISO | Gladys | VSPI |
| 23 | out | microSD MOSI | Gladys | VSPI |
| 5V pin | power in | Buck converter 5 V output | Oscar | Also powers SD module VCC if it is a 5 V module |
| 3V3 pin | power out | INA260 VIN, Hall pull-up | | Under 100 mA total |
| GND | | Common ground with controller and battery negative | everyone | Required for the throttle signal to mean anything |

**Free for teammates:** GPIO 4, 13, 14, 16, 17, 32, 35, 36, 39 (35/36/39 are input-only).
**Do not use:** 6-11 (flash), 0/2/12/15 (boot strapping), and 1/3 (USB serial).
**Hall sensor:** use an open-collector type. An A3144 needs 4.5 V or more, so power it from 5 V, but pull its output up to 3.3 V only (never 5 V).

## 2. I2C bus (GPIO 21 / 22, 100 kHz)

| Address | Device | Owner | Notes |
|---|---|---|---|
| 0x40 | INA260 power monitor | Gladys | A0 = A1 = GND (default). Range 0x40-0x4F reserved for INA-type parts |
| 0x68 or 0x69 | IMU for grade (e.g. ICM-20948), if used | Caitlyn | Confirm which address the breakout uses |

Each breakout has its own pull-ups; with more than three boards on the bus, remove extras so the total is not below about 2.2 kohm.

## 3. Data each subsystem gives the main ESP32

| Input | Units | Sign / range | Rate | Source | If missing |
|---|---|---|---|---|---|
| Rider torque | N*m at the crank | >= 0 (0 when coasting) | 20 Hz over BLE | Juan's crank node | >300 ms old -> dynamic assist off |
| Cadence | rpm | >= 0 | 20 Hz over BLE | Juan's crank node | Not pedaling -> assist off |
| Road grade | % (100 * rise / run) | uphill positive | >= 10 Hz, filtered | Caitlyn | Use 0 (no grade term) |
| Wheel speed | km/h | >= 0 | per magnet pass | Hall sensor on GPIO 33 | 0 after 2 s without a pulse |
| Battery V, I | V, A | I >= 0 (no regen) | 100 Hz | INA260 | Logged as 0, warning printed |

Grade (Caitlyn): done -- `grade.h` (her 0.7 baro + 0.3 IMU fusion, 15 m barometer window, IMU level offset) and `grade_sensors.cpp` (BMP390 + MPU-6050 on GPIO21/22) fill `sensors.gradePct` at 10 Hz. Checked against her Python in `pc_sim/test_grade.cpp`.

## 4. SD card log format

One file per ride: `/ride_001.csv`, `/ride_002.csv`, ... (new file at each power-up, or serial command `n`).
10 rows per second. The first row is this header:

| Column | Units | Meaning |
|---|---|---|
| t | s | Time since power-up |
| i_ref | A | Current the assist law asked for |
| i_batt | A | Measured battery current (INA260) |
| i_motor | A | Same as i_batt for now (motor current is not measured directly) |
| throttle | 0-1 | Command sent to the controller (1 = 4.95 V) |
| speed_kmh | km/h | Wheel speed from Hall sensor |
| grade_pct | % | Road grade used by the assist law |
| wh | Wh | Battery energy used since power-up / last `z` |
| mode | 0/1/2 | 0 = Off, 1 = Static, 2 = Dynamic |
| v_batt | V | Pack voltage |
| tripped | 0/1 | 1 = over-current trip latched |
| torque_nm | N*m | Rider torque used (0 if stale) |
| cadence_rpm | rpm | Cadence from crank node |
| dist_km | km | Distance since power-up / last `z` |
| torque_fresh | 0/1 | 1 = torque packet within 300 ms |
| brake | 0/1 | 1 = brake detected |

Wh/km for a ride = wh at the end / dist_km at the end. `pc_sim/plot.py ride_001.csv` plots a file.

## 5. Bluetooth torque packet (summary)

Crank node = peripheral named `ebike-crank`; main ESP32 = central.
Service `6e1f0001-7c3a-4b8e-9d2a-ec155b1ce001`, characteristic `6e1f0002-7c3a-4b8e-9d2a-ec155b1ce001` (notify).
8 bytes, little-endian, every 50 ms:

| Bytes | Type | Field | Units |
|---|---|---|---|
| 0-1 | uint16 | seq | +1 per packet |
| 2-3 | int16 | torque | 0.01 N*m |
| 4-5 | uint16 | cadence | 0.1 rpm |
| 6 | uint8 | flags | bit0 sensor OK, bit1 node battery low |
| 7 | uint8 | version | 1 |

Full details and the reference sender: `torque_node_interface.md`, `crank_node_test/`.

## 6. Serial commands (115200 baud, newline)

`t 0.3` open-loop throttle · `i 3` current reference (A) · `m off|static|dynamic` · `s` stop · `g kp ki` gains ·
`z` reset energy and distance · `n` new SD file · `f 15` fake torque (N*m) / `f off` · `?` status
