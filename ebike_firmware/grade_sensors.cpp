// grade_sensors.cpp -- see grade_sensors.h.
// BMP390 compensation formulas: Bosch BMP390 datasheet, section 8.4/8.5 (floating point).
#include "grade_sensors.h"
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

namespace {
uint8_t bmpAddr = 0, mpuAddr = 0;
float lastPa = NAN;

// BMP390 calibration (datasheet "par_*" values)
double parT1, parT2, parT3, parP1, parP2, parP3, parP4, parP5, parP6, parP7, parP8, parP9, parP10, parP11;   // double: ~1e-19 terms, runs at 10 Hz

bool present(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

void writeReg(uint8_t a, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(reg); Wire.write(v); Wire.endTransmission();
}

bool readRegs(uint8_t a, uint8_t reg, uint8_t* buf, int n) {
  Wire.beginTransmission(a); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)a, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool bmpBegin() {
  uint8_t id = 0;
  for (uint8_t a : {(uint8_t)0x77, (uint8_t)0x76}) {
    if (present(a) && readRegs(a, 0x00, &id, 1) && (id == 0x60 || id == 0x50)) { bmpAddr = a; break; }
  }
  if (!bmpAddr) return false;
  writeReg(bmpAddr, 0x7E, 0xB6);              // soft reset
  delay(10);
  uint8_t c[21];
  if (!readRegs(bmpAddr, 0x31, c, 21)) { bmpAddr = 0; return false; }
  auto u16 = [&](int i) { return (double)(uint16_t)(c[i] | (c[i + 1] << 8)); };
  auto s16 = [&](int i) { return (double)(int16_t)(c[i] | (c[i + 1] << 8)); };
  auto s8 = [&](int i) { return (double)(int8_t)c[i]; };
  parT1 = u16(0) * 256.0;                  // / 2^-8
  parT2 = u16(2) / 1073741824.0;           // / 2^30
  parT3 = s8(4) / 281474976710656.0;       // / 2^48
  parP1 = (s16(5) - 16384.0) / 1048576.0; // (parP1 - 2^14) / 2^20
  parP2 = (s16(7) - 16384.0) / 536870912.0; // (parP2 - 2^14) / 2^29
  parP3 = s8(9) / 4294967296.0;            // / 2^32
  parP4 = s8(10) / 137438953472.0;         // / 2^37
  parP5 = u16(11) * 8.0;                   // / 2^-3
  parP6 = u16(13) / 64.0;                  // / 2^6
  parP7 = s8(15) / 256.0;                  // / 2^8
  parP8 = s8(16) / 32768.0;                // / 2^15
  parP9 = s16(17) / 281474976710656.0;     // / 2^48
  parP10 = s8(19) / 281474976710656.0;     // / 2^48
  parP11 = s8(20) / 36893488147419103232.0; // / 2^65
  writeReg(bmpAddr, 0x1C, 0x0B);   // OSR: pressure x8, temperature x2
  writeReg(bmpAddr, 0x1D, 0x03);   // ODR 25 Hz
  writeReg(bmpAddr, 0x1F, 0x04);   // IIR filter coefficient 3
  writeReg(bmpAddr, 0x1B, 0x33);   // pressure + temperature on, NORMAL mode (runs by itself)
  delay(50);
  return true;
}

bool mpuBegin() {
  for (uint8_t a : {(uint8_t)0x68, (uint8_t)0x69}) if (present(a)) { mpuAddr = a; break; }
  if (!mpuAddr) return false;
  writeReg(mpuAddr, 0x6B, 0x00);   // wake up
  writeReg(mpuAddr, 0x1A, 0x03);   // digital low-pass ~44 Hz
  writeReg(mpuAddr, 0x1C, 0x00);   // accel +-2 g
  delay(50);
  return true;
}
}  // namespace

namespace GradeSensors {
void begin() {
  bool b = bmpBegin(), m = mpuBegin();
  Serial.printf("# grade sensors: BMP390 %s, MPU-6050 %s\n",
                b ? (bmpAddr == 0x77 ? "OK (0x77)" : "OK (0x76)") : "NOT FOUND (grade uses IMU only)",
                m ? (mpuAddr == 0x68 ? "OK (0x68)" : "OK (0x69)") : "NOT FOUND (grade uses barometer only)");
}
bool baroOk() { return bmpAddr != 0; }
bool imuOk() { return mpuAddr != 0; }
float pressurePa() { return lastPa; }

float altitudeM() {
  if (!bmpAddr) return NAN;
  uint8_t d[6];
  if (!readRegs(bmpAddr, 0x04, d, 6)) return NAN;
  double uP = (double)((uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16));
  double uT = (double)((uint32_t)d[3] | ((uint32_t)d[4] << 8) | ((uint32_t)d[5] << 16));
  // temperature (deg C)
  double pd1 = uT - parT1;
  double t = pd1 * parT2 + pd1 * pd1 * parT3;
  // pressure (Pa)
  double out1 = parP5 + parP6 * t + parP7 * t * t + parP8 * t * t * t;
  double out2 = uP * (parP1 + parP2 * t + parP3 * t * t + parP4 * t * t * t);
  double out3 = uP * uP * (parP9 + parP10 * t) + uP * uP * uP * parP11;
  double pa = out1 + out2 + out3;
  if (!(pa > 30000.0 && pa < 110000.0)) return NAN;   // reject garbage
  lastPa = (float)pa;
  return 44330.0f * (1.0f - powf((float)(pa / 101325.0), 0.1903f));   // only CHANGES in altitude matter
}

bool readAccel(float& ax, float& ay, float& az) {
  if (!mpuAddr) return false;
  uint8_t d[6];
  if (!readRegs(mpuAddr, 0x3B, d, 6)) return false;
  ax = (int16_t)((d[0] << 8) | d[1]) / 16384.0f;
  ay = (int16_t)((d[2] << 8) | d[3]) / 16384.0f;
  az = (int16_t)((d[4] << 8) | d[5]) / 16384.0f;
  return true;
}
}  // namespace GradeSensors
