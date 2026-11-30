// grade_sensors.h -- reads Caitlyn's sensors on the shared I2C bus (GPIO21/22,
// same bus as the INA260 at 0x40):
//   BMP390 barometer   0x77 (or 0x76)  -> altitude
//   MPU-6050 IMU       0x68 (or 0x69)  -> acceleration (for pitch)
// No extra libraries. Both chips run continuously on their own, so a read is
// just a short I2C transfer and never makes the control loop wait.
//
// Wiring: VCC -> 3V3, GND -> GND, SDA -> GPIO21, SCL -> GPIO22.
// Mount the IMU flat with its X arrow pointing FORWARD (else set pitchSign = -1 in grade.h).
#pragma once
#include <stdint.h>

namespace GradeSensors {
void begin();                     // call after Wire.begin()
bool baroOk();
bool imuOk();
float altitudeM();                // NAN if the read failed
float pressurePa();               // last pressure (for the '?' status)
bool readAccel(float& ax, float& ay, float& az);   // in g; false if the read failed
}
