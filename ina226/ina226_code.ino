// Original XIAO bench-test wiring.
// Main ESP32 integration must use the project's
// existing I2C pins (typically GPIO 21 / GPIO 22).

#include <Wire.h>

#define SDA_PIN D7
#define SCL_PIN D10

// INA226 I2C address
const uint8_t INA_ADDR = 0x44;

// Current calibration constants
const float R_SHUNT = 0.00209517;
const float SHUNT_OFFSET = -0.00000947;

// Bus voltage calibration constants
// Not calibrated yet
const float BUS_GAIN = 1.0;
const float BUS_OFFSET = 0.0;

// INA226 register addresses
const uint8_t REG_CONFIG = 0x00;
const uint8_t REG_SHUNT = 0x01;
const uint8_t REG_BUS = 0x02;

// Write to INA226 register
bool writeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  Wire.write(value >> 8);
  Wire.write(value & 0xFF);
  return Wire.endTransmission() == 0;
}

// Read from INA226 register
bool readRegister(uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(INA_ADDR, (uint8_t)2) != 2)
    return false;

  value = ((uint16_t)Wire.read() << 8);
  value |= Wire.read();

  return true;
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  Serial.println("Initializing INA226...");

  uint16_t manufacturer;
  uint16_t device;

  if (!readRegister(0xFE, manufacturer) ||
      !readRegister(0xFF, device) ||
      manufacturer != 0x5449 ||
      (device & 0xFFF0) != 0x2260) {

    Serial.println("INA226 not found!");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("INA226 found at 0x44");

  // Reset INA226
  writeRegister(REG_CONFIG, 0x8000);
  delay(100);

  // Configuration:
  // 16-sample hardware averaging
  // 1.1 ms bus conversion time
  // 1.1 ms shunt conversion time
  // Continuous shunt and bus measurement

  if (!writeRegister(REG_CONFIG, 0x4527)) {
    Serial.println("Configuration failed!");

    while (true) {
      delay(1000);
    }
  }

  delay(100);

  Serial.println("Calibration loaded");

  Serial.print("Effective shunt resistance: ");
  Serial.print(R_SHUNT * 1000, 6);
  Serial.println(" mOhm");

  Serial.print("Shunt offset: ");
  Serial.print(SHUNT_OFFSET * 1000000, 2);
  Serial.println(" uV");

  Serial.println("------------------------------");
}

void loop() {
  uint16_t rawShunt;
  uint16_t rawBus;

  if (!readRegister(REG_SHUNT, rawShunt) ||
      !readRegister(REG_BUS, rawBus)) {

    Serial.println("Communication error!");
    delay(500);
    return;
  }

  // Raw sensor measurements
  float rawShuntVoltage =
      (int16_t)rawShunt * 0.0000025;

  float rawBusVoltage = rawBus * 0.00125;

  // Apply calibration
  float shuntVoltage =
      rawShuntVoltage - SHUNT_OFFSET;

  float busVoltage =
      rawBusVoltage * BUS_GAIN + BUS_OFFSET;

  // Calculate current and power
  float current = shuntVoltage / R_SHUNT;
  float power = busVoltage * current;

  // Display measurements
  Serial.print("Bus: ");
  Serial.print(busVoltage, 4);
  Serial.print(" V");

  Serial.print(" | Raw Shunt: ");
  Serial.print(rawShuntVoltage * 1000, 5);
  Serial.print(" mV");

  Serial.print(" | Current: ");
  Serial.print(current, 5);
  Serial.print(" A");

  Serial.print(" | Power: ");
  Serial.print(power, 4);
  Serial.println(" W");

  delay(500);
}
