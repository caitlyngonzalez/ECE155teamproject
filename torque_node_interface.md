# Crank torque node → main ESP32: interface (Juan ↔ Gladys)

Please read this and say if anything should change before we both build to it.

## Link
- **Bluetooth LE.** The crank node (XIAO ESP32-C3) is the *peripheral*: it advertises and sends data. The main ESP32 is the *central*: it finds the node, connects, and subscribes.
- Service UUID: `6e1f0001-7c3a-4b8e-9d2a-ec155b1ce001`
- Characteristic UUID: `6e1f0002-7c3a-4b8e-9d2a-ec155b1ce001` (READ + NOTIFY)
- Device name: `ebike-crank`

## Message: 8 bytes, little-endian, one notification every 50 ms (20 Hz)

| Bytes | Type | Field | Units | Example |
|---|---|---|---|---|
| 0–1 | uint16 | seq | counts up by 1 each packet, wraps | 0, 1, 2, … |
| 2–3 | int16 | torque | **0.01 N·m** at the crank | 1234 = 12.34 N·m |
| 4–5 | uint16 | cadence | **0.1 rpm** | 650 = 65.0 rpm |
| 6 | uint8 | flags | bit0 = sensor OK/calibrated, bit1 = node battery low | 0x01 |
| 7 | uint8 | version | currently 1 | 1 |

`torque_packet.h` encodes and decodes this. The same file is in both `ebike_firmware/` and `crank_node_test/`, and **the two copies must stay identical**.

## What the torque value should be
- Torque **at the crank**, in N·m, averaged over roughly the last half crank revolution (or low-pass filtered). It shouldn't be the raw strain-gauge reading.
- Positive = rider pushing forward. Report 0 (not a negative number) when coasting.
- Calibrate so a known weight on the pedal at a known arm length reads correctly (torque = weight × g × arm length).

## What happens if packets stop
- If no valid packet arrives for **300 ms**, the main ESP32 treats torque as stale, and **dynamic assist turns off** until packets come back. Static mode is unaffected.
- If bit0 (sensor OK) is 0, the main ESP32 also ignores the torque.
- Cadence above **15 rpm** counts as "pedaling". Assist only runs while pedaling, in both modes.

## For Juan
`crank_node_test/crank_node_test.ino` already does all the Bluetooth work and sends a fake torque wave. Replace `readTorqueNm()`, `readCadenceRpm()`, `sensorOk()` and `batteryLow()` with the real HX711 and cadence code; nothing else needs to change.
