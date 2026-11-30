# Closed-loop test: Juan's torque node -> main ESP32 -> motor

For Oscar and Juan. Bench setup: 12 V supply, 2 A limit, IRLB8721 drive stage, 20 kHz PWM.

## 1. Upload
- **Main ESP32:** open `ebike_firmware/ebike_firmware.ino`, upload, then open the Serial Monitor at 115200 baud with line ending "Newline".
  - The startup line should show `kp=0.0450 ki=3.750`. If it doesn't, you have old code.
- **Crank node (XIAO C3):** Juan's real torque code.
  - It must advertise as `ebike-crank`.
  - It must use the same `torque_packet.h`; the copy in `ebike_firmware/` has to be identical.

## 2. Check the link (motor off)
- `f off` turns off fake torque.
- `?` should show `BLE: connected, fresh=1`, with `rx` counting up and `lost` near 0.
- Push on the pedal: the torque reading should rise. Coasting should read about 0, never negative.
- If it says `searching`:
  - Check the node name and UUIDs (in `torque_node_interface.md`).
  - Make sure the node is powered and within a few metres.
  - Reset both boards.

## 3. Close the loop
1. Type `m dynamic`. Assist runs only while cadence is above 15 rpm.
2. Pedal and push. Watch the log:
   - **Expected:** `i_ref ≈ 0.15 × torque` (10 N·m → 1.5 A).
   - Measured current `i` should follow `i_ref` within about 1 s.
3. Stop pedaling: `i_ref` should drop to 0.
4. Pull the brake: duty goes to 0 at once.
5. Unplug or reset the node: assist should turn off within 0.3 s.

## Watch out
- **2 A supply limit:** about 13 N·m of rider torque already asks for 2 A. Push gently.
- **Don't use `m static` on the bench supply.** It commands a fixed 4 A.
- **Grade adds current in dynamic mode:** 0.6 A per % uphill. If `i_ref` isn't 0 with no pedal torque, check the grade value in `?`.
- **`s` stops the motor at any time.** Logging keeps running.
- **Don't move to the 24 V battery / AOD4184 without Gladys.** The gains have to be retuned, and the PWM may need to go back to 1 kHz.

## Save the data
- Type `n` before each test to start a new `/ride_NNN.csv` on the SD card.
- Write down which file goes with which test.
- Paste the serial log into a text file too.
