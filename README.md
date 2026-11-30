# E-assist firmware (Gladys)

```
ebike_firmware/        <- open this folder in Arduino IDE (ESP32 Dev Module)
  ebike_firmware.ino   hardware layer: INA260, DAC throttle, brake, button, Hall ISR, serial commands
  control.h / .cpp     ALL control logic: PI current loop, assist law, energy meter (no Arduino code)
  sensors.h            wheel speed/distance math + torque-link freshness (no Arduino code)
  torque_packet.h      the 8-byte BLE message format (shared with crank_node_test/)
  sd_logger.h / .cpp   writes /ride_NNN.csv to the microSD card (background task)
  torque_ble.h / .cpp  BLE receiver for the crank torque node (background task)
crank_node_test/       Bluetooth sender for Juan's XIAO ESP32-C3 (sends fake torque for now)
pc_sim/
  sim.cpp              runs control.cpp against a simulated 775 motor + speed controller + bike
  plot.py              plots a run (or an SD ride log) and prints rise time / overshoot
  analyze.py           static vs dynamic Wh/km from a road run
  test_sensors.cpp     laptop tests for sensors.h and the BLE packet format
  test_grade.cpp       laptop tests for grade.h (Caitlyn's grade method), vs her Python on data/danehy_*.csv
  test_safety.cpp      laptop tests: trip, caps, ramp, brake, assist gating, mode button
  design_gains.py      state-space model -> PI gains (saves gain_design.png)
docs/
  throttle_schematic.py / .png   throttle interface circuit (pip install schemdraw to redraw)
team_interface.md          pins, I2C addresses, SD columns, BLE format: the team contract
torque_node_interface.md   the agreement with Juan: UUIDs, packet bytes, units, timeout
```

## Pins (main ESP32)

| Pin | Use |
|---|---|
| 25 (DAC) | throttle -> MCP6002 -> speed controller |
| 34 | brake / throttle-signal sense (via 10k/20k divider) |
| 21 / 22 | I2C SDA / SCL -> INA260 |
| 27 | mode button to GND |
| 26 | mode LED (330 ohm) |
| 33 | wheel Hall sensor or reed switch to GND (internal pull-up; add external 10k to 3.3 V) |
| 5 / 18 / 19 / 23 | microSD module CS / SCK / MISO / MOSI |


## 1. Run the simulation on your laptop (no hardware needed)

```
cd pc_sim
g++ -O2 -std=c++17 -I../ebike_firmware sim.cpp ../ebike_firmware/control.cpp -o sim
./sim stand > stand.csv && python3 plot.py stand.csv
./sim road  > road.csv  && python3 plot.py road.csv
```
(Windows: use WSL, or install MinGW g++. Python needs numpy + matplotlib.)

Tune `kp`, `ki`, `rampPerSec` in `control.h`, rebuild, re-run. Targets from the report:
rise time < 0.3 s, overshoot < 15 %.

Tests (no hardware):
```
g++ -std=c++17 -I../ebike_firmware test_sensors.cpp -o test_sensors && ./test_sensors
g++ -std=c++17 -I../ebike_firmware test_grade.cpp -o test_grade && ./test_grade
g++ -std=c++17 -I../ebike_firmware test_safety.cpp ../ebike_firmware/control.cpp -o test_safety && ./test_safety
```

Gain design (re-run after the bench test with measured R, Ke, tau_c, dead band in PLANT):
```
python3 design_gains.py
```

## 2. When the ESP32 arrives

1. Arduino IDE -> Boards Manager -> install "esp32 by Espressif".
2. Library Manager -> install "Adafruit INA260 Library".
3. Board: "ESP32 Dev Module". Open `ebike_firmware/ebike_firmware.ino`, upload.
4. Serial Monitor, 115200 baud, line ending "Newline".

## 3. Bench bring-up order (serial commands)

| Step | Command | Check |
|---|---|---|
| DAC + op-amp only | `t 0.5` | op-amp output ~2.5 V on a multimeter |
| Controller, open loop, current-limited bench supply | `t 0.1`, `t 0.2`, ... | where the motor starts (dead band), current per step |
| Closed loop | `i 1.0`, then `i 3.0` | measured current settles on the reference |
| Tune live | `g 0.05 1.25` | change gains without re-uploading |
| Stop | `s` | throttle to 0 immediately |
| Status | `?` | SD file name, BLE link, wheel speed |
| Fake rider (no crank node yet) | `m dynamic`, then `f 15` | assist responds to 15 N*m; `f off` to stop faking |
| New ride file | `n` | next /ride_NNN.csv on the SD card |

Wheel: spin it by hand with the magnet passing the Hall sensor; `?` should show a speed.
Set `circumferenceM` in `sensors.h` to your measured wheel roll-out.

BLE: flash `crank_node_test` onto any second ESP32 / the XIAO; the main board prints
"# BLE: torque node connected" and `?` shows torque ~0-20 N*m.

SD: format the card FAT32. After a ride, put the card in the laptop and run
`python3 pc_sim/plot.py ride_001.csv`.

If the sketch ever gets too big to upload, use Tools -> Partition Scheme -> "Huge APP".

Copy the serial output into a .csv and run `python3 pc_sim/plot.py yourfile.csv` - same plots, real data.

## Plant numbers to measure and put into pc_sim/sim.cpp

| Number | How |
|---|---|
| R (winding resistance) | multimeter across motor terminals, rotate shaft, average |
| Ke (= Kt) | no-load rpm at a known voltage: Ke = V / (rpm * 2*pi/60) |
| controller lag, dead band | `t` steps with the motor running, watch current rise |
| b/m (bike drag) | coast-down test on flat ground |

## Note: what the INA260 actually measures

It sits on the battery line, so it measures **battery** current. With a PWM controller,
battery current is about duty x motor current. The loop here controls battery current,
which is proportional to electrical power at a given battery voltage - fine for assist
and exactly what the Wh/km metric uses. If you later want true motor torque control,
estimate motor current as battery current / duty once you have measured the throttle-to-duty map.
