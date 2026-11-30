// torque_ble.h -- receives crank torque from Juan's node over Bluetooth LE.
//
// The main ESP32 is the BLE "central": it scans for a device advertising
// TORQUE_SERVICE_UUID, connects, and subscribes to notifications. Scanning
// and connecting can block for seconds, so they run in their own task on
// core 0 -- the control loop on core 1 never waits on Bluetooth.
// If the link drops, it keeps rescanning and reconnects by itself.
#pragma once
#include <stdint.h>

struct TorqueReading {
  bool fresh;          // a valid packet arrived within the timeout
  float torqueNm;      // 0 when not fresh
  float cadenceRpm;    // 0 when not fresh
  bool pedaling;
  bool connected;
  uint32_t received, lost;
};

namespace TorqueBle {
void begin();                    // start BLE + the background connect task
TorqueReading read();            // safe to call from the control loop
}
