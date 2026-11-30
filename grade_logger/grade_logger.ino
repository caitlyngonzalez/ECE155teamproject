// grade_logger.ino -- record raw BMP390 + MPU-6050 data on the trail (for Caitlyn).
// No grade math here: it just logs raw readings so the grade method can be
// tested offline on REAL data.
//
// Board: "ESP32 Dev Module".  Library: "Adafruit BMP3XX Library" (Library Manager).
// The MPU-6050 is read directly over I2C (no library needed).
//
// Wiring (both sensors share the same 4 wires):
//   sensor VCC -> ESP32 3V3     sensor GND -> ESP32 GND
//   sensor SDA -> GPIO21        sensor SCL -> GPIO22
//
// Output: CSV at 20 Hz over USB (115200 baud). Save it with log_serial.py.
//   t_ms, pressure_pa, temp_c, alt_m, ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps, mark
// Press the ESP32's BOOT button at landmarks (start, top of hill, end):
// "mark" counts up by 1 each press, so you can line the log up with the trail.
//
// Procedure: mount the board flat on the bike, stand still on LEVEL ground for 10 s
// (IMU zero), press BOOT, then ride/walk. Press BOOT at each landmark.

#include <Wire.h>
#include <Adafruit_BMP3XX.h>

const uint32_t PERIOD_MS = 50;     // 20 Hz
const int PIN_MARK = 0;            // BOOT button, LOW when pressed
const float SEA_LEVEL_HPA = 1013.25f;  // only offsets altitude; height CHANGES are what matter

Adafruit_BMP3XX bmp;
uint8_t mpuAddr = 0x68;
bool bmpOk = false, mpuOk = false;
uint32_t marks = 0, lastPress = 0, lastSample = 0;

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

bool mpuBegin() {
  for (uint8_t a : {0x68, 0x69}) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { mpuAddr = a; break; }
    if (a == 0x69) return false;
  }
  mpuWrite(0x6B, 0x00);  // wake up
  mpuWrite(0x1A, 0x03);  // digital low-pass ~44 Hz
  mpuWrite(0x1B, 0x00);  // gyro +-250 dps
  mpuWrite(0x1C, 0x00);  // accel +-2 g
  delay(50);
  return true;
}

bool mpuRead(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  Wire.beginTransmission(mpuAddr); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)mpuAddr, 14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) r[i] = (int16_t)((Wire.read() << 8) | Wire.read());
  ax = r[0] / 16384.0f; ay = r[1] / 16384.0f; az = r[2] / 16384.0f;   // g
  gx = r[4] / 131.0f;   gy = r[5] / 131.0f;   gz = r[6] / 131.0f;     // deg/s (r[3] = temperature)
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_MARK, INPUT_PULLUP);
  Wire.begin(21, 22);
  Wire.setClock(400000);
  delay(200);

  bmpOk = bmp.begin_I2C(0x77) || bmp.begin_I2C(0x76);
  if (bmpOk) {
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
  }
  mpuOk = mpuBegin();

  Serial.printf("# BMP390: %s   MPU-6050: %s (0x%02X)\n", bmpOk ? "OK" : "NOT FOUND",
                mpuOk ? "OK" : "NOT FOUND", mpuAddr);
  Serial.println("t_ms,pressure_pa,temp_c,alt_m,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,mark");
}

void loop() {
  uint32_t now = millis();

  if (digitalRead(PIN_MARK) == LOW && now - lastPress > 500) {   // debounced
    lastPress = now;
    marks++;
    Serial.printf("# MARK %lu\n", (unsigned long)marks);
  }

  if (now - lastSample < PERIOD_MS) return;
  lastSample = now;

  float p = NAN, tC = NAN, alt = NAN;
  if (bmpOk && bmp.performReading()) {
    p = bmp.pressure; tC = bmp.temperature;
    alt = 44330.0f * (1.0f - powf((p / 100.0f) / SEA_LEVEL_HPA, 0.1903f));
  }
  float ax = NAN, ay = NAN, az = NAN, gx = NAN, gy = NAN, gz = NAN;
  if (mpuOk) mpuRead(ax, ay, az, gx, gy, gz);

  Serial.printf("%lu,%.1f,%.2f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%lu\n",
                (unsigned long)now, p, tC, alt, ax, ay, az, gx, gy, gz, (unsigned long)marks);
}
