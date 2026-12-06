// ebike_firmware.ino -- ESP32 hardware layer for the e-assist bike.
// All control math lives in control.h / control.cpp (tested on a laptop in pc_sim/).
// This file only reads sensors, writes the throttle, and offers a serial
// command interface for bench testing.
//
// Board: ESP32-DevKitC-32E ("ESP32 Dev Module" in Arduino IDE)
// Libraries: "Adafruit INA260 Library" only if USE_INA226 = 0 (INA226 needs no library)
//
// Drive stage: logic-level MOSFET module (AOD4184-type) switched by PWM on GPIO25.
// "throttle" everywhere below = PWM duty 0..1 = fraction of battery voltage on the motor.
// (The old DAC + op-amp + 555 speed-controller version is in archive/ebike_firmware_dac.)
//
// Serial Monitor at 115200 baud, line ending "Newline". Commands:
//   t 0.25   open-loop throttle (0..1) -- bench bring-up and system ID
//   i 3.0    closed-loop current reference in amps
//   m off | m static | m dynamic      assist mode (outer loop)
//   s        stop everything
//   g kp ki  set PI gains, e.g. "g 0.05 1.25"
//   z        reset the energy meter and distance
//   n        start a new ride file on the SD card
//   f 15     FAKE rider torque 15 N*m + pedaling (bench test without the crank node)
//   f off    stop faking, use the real torque node again
//   h 5      FAKE road grade 5 % (bench test of the grade term), h off = real sensors
//   l        re-level the IMU (bike standing still on level ground, takes 2 s)
//   v 4      FAKE wheel speed 4 km/h (walking pace) -> also counts distance; v off = real wheel sensor
//   d on     TRAIL DEMO: barometer-only grade, very sensitive grade gain, bench current limits,
//            fake walking speed 4 km/h. Then: m dynamic, f 2  (fixed torque). d off = bike settings
//   ?        status: SD file, BLE link, speed, grade
#include <Wire.h>
#include "control.h"
#include "sensors.h"
#include "sd_logger.h"
#include "torque_ble.h"
#include "grade.h"           // Caitlyn: grade estimate (pure C++, tested in pc_sim/test_grade.cpp)
#include "grade_sensors.h"   // Caitlyn: BMP390 + MPU-6050 on the shared I2C bus

// ---------------- Pins ----------------
const int PIN_PWM = 25;           // PWM -> MOSFET module PWM/TRIG input (module GND to ESP32 GND)
const int PIN_BRAKE = 32;         // brake lever switch to GND, internal pull-up (LOW = braking)
const int PIN_MODE_BUTTON = 27;   // to GND, internal pull-up
const int PIN_MODE_LED = 26;      // through 330 ohm to GND
const int PIN_SDA = 21, PIN_SCL = 22;
const int PIN_HALL = 33;          // wheel Hall sensor / reed switch to GND, internal pull-up (+ external 10k recommended)
const int PIN_SD_CS = 5;          // microSD module: CS=5, SCK=18, MISO=19, MOSI=23

// ---------------- Timing ----------------
const uint32_t INNER_MS = 10;    // 100 Hz current loop
const uint32_t OUTER_MS = 20;    // 50 Hz assist law
const uint32_t PRINT_MS = 100;   // 10 Hz serial log

// ---- Current / voltage sensor ----
// 1 = INA226 reading an external 30 A / 75 mV shunt (Dec 6: INA260 died in the motor-terminal short)
// 0 = original Adafruit INA260 (internal 2 mOhm shunt)
#define USE_INA226 1
#if USE_INA226
uint8_t INA226_ADDR = 0x40;                  // found automatically at boot (0x40-0x4F)
// Juan's bench calibration, Dec 6 (0-1 A verified; higher currents NOT yet verified):
const float SHUNT_OHMS   = 0.00209517f;      // effective shunt resistance, ohm (2.095 mOhm)
const float SHUNT_OFFSET = -0.00000947f;     // shunt voltage offset, V (-9.47 uV); subtracted below
const float BUS_GAIN = 1.0f, BUS_OFFSET = 0.0f;   // bus voltage not yet calibrated
bool ina226Write(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(reg); Wire.write((uint8_t)(val >> 8)); Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}
bool ina226Read(uint8_t reg, int16_t &out) {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;            // plain stop: INA226 keeps the register pointer
  if (Wire.requestFrom((uint8_t)INA226_ADDR, (uint8_t)2) != 2) return false;
  if (Wire.available() < 2) return false;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  out = (int16_t)((hi << 8) | lo);
  return true;
}
bool ina226Begin() {
  // List every I2C device on the bus (debug), then look for the INA226 at 0x40-0x4F.
  Serial.print("# I2C scan:");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf(" 0x%02X", a);
  }
  Serial.println();
  bool found = false;
  for (uint8_t a = 0x40; a <= 0x4F && !found; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() != 0) continue;
    INA226_ADDR = a;
    int16_t id = 0;
    bool ok = ina226Read(0xFE, id);
    Serial.printf("# 0x%02X answers, ID reg = 0x%04X%s\n", a, (uint16_t)id, ok ? "" : " (read failed)");
    int16_t dev = 0;
    bool okDev = ina226Read(0xFF, dev);
    if (ok && okDev && (uint16_t)id == 0x5449 && ((uint16_t)dev & 0xFFF0) == 0x2260) found = true;
  }
  if (!found) return false;
  // avg 4 samples, 1.1 ms bus + shunt conversion, continuous shunt+bus
  return ina226Write(0x00, 0x4327);
}
#else
#include <Adafruit_INA260.h>
Adafruit_INA260 ina;
#endif
CurrentLoop currentLoop;
AssistLaw assistLaw;
EnergyMeter energy;

enum class RunState { Stopped, OpenLoop, CurrentRef, Assist };
RunState state = RunState::Stopped;
Mode mode = Mode::Off;

float openLoopThrottle = 0, manualIRef = 0, iRef = 0, throttle = 0;
float iBatt = 0, vBatt = 0;
bool inaOk = false;

AssistInputs sensors = {0, 0, 0, false, false, false};

// Wheel speed: the interrupt only feeds pulse times into WheelSpeed (sensors.h).
WheelSpeed wheel;
portMUX_TYPE wheelMux = portMUX_INITIALIZER_UNLOCKED;
void IRAM_ATTR hallIsr() {
  portENTER_CRITICAL_ISR(&wheelMux);
  wheel.onPulse(micros());
  portEXIT_CRITICAL_ISR(&wheelMux);
}
float wheelSpeedKmh() {
  portENTER_CRITICAL(&wheelMux);
  float v = wheel.speedKmh(micros());
  portEXIT_CRITICAL(&wheelMux);
  return v;
}
float wheelDistanceKm() {
  portENTER_CRITICAL(&wheelMux);
  float d = wheel.distanceKm();
  portEXIT_CRITICAL(&wheelMux);
  return d;
}

TorqueReading torque = {};
bool fakeTorque = false;      // "f" command: bench testing without Juan's node
float fakeTorqueNm = 0;
bool sdOk = false;

GradeEstimator grade;         // Caitlyn's baro + IMU fusion
bool fakeGrade = false;       // "h" command
float fakeGradePct = 0;
const int GRADE_EVERY = 5;    // update grade every 5th outer tick = 10 Hz
bool fakeSpeed = false;       // "v" command
float fakeSpeedKmh = 0, fakeDistM = 0;
bool demoMode = false;        // "d on": trail demo with the bench MOSFET
const float DEMO_KGRADE = 0.07f;   // A per % grade: 10 % hill -> +0.7 A (bike value 0.6)
const float DEMO_IMAX = 1.2f;      // A, keeps the IRLZ14 safe (bike value 8)
const float DEMO_ITRIP = 2.5f;     // A, emergency stop (bike value 14)
const float DEMO_WALK_KMH = 4.0f;  // fake speed while walking (no wheel sensor)
// SPEED CAP (Dec 6): a free-spinning motor draws almost no current, so the current loop
// never reaches i_ref and keeps raising throttle until it hits the duty limit (= full 24 V
// = full speed). Capping the motor voltage caps the no-load speed. 6 V ~ 1/4 of top speed.
const float DEMO_VMOTOR = 6.0f;    // V average on the motor (bike value 24). Change live with "x <volts>"
const float DEMO_RAMP = 0.15f;     // throttle change per second (bike 2.0): 0 -> 6 V takes ~1.5 s
// What the bike does at power-on, so no laptop is needed (same as typing "d on" + "m dynamic").
const bool BOOT_DEMO = true;        // true = trail demo limits (1.2 A). false = full bike settings (8 A, real wheel sensor)
const Mode BOOT_MODE = Mode::Dynamic;  // Mode::Off = wait for button/serial like before
float bikeKGrade, bikeIMax, bikeITrip, bikeVMotor, bikeRamp;   // saved at boot, restored by "d off"

// ---------------- PWM output ----------------
// 20 kHz is above hearing (no whine). If your module has a 4-pin optocoupler chip
// (marked PC817) on its input, it cannot switch that fast: set PWM_FREQ to 1000.
const uint32_t PWM_FREQ = 20000;
const uint8_t PWM_BITS = 10;                     // 0..1023
const uint32_t PWM_MAX = (1u << PWM_BITS) - 1;
const uint8_t PWM_CH = 0;                        // only used on ESP32 Arduino core 2.x

void setupPwm() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(PWM_CH, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_PWM, PWM_CH);
#endif
}

// ---------------- Hardware helpers ----------------
void writeThrottle(float u) {
  if (u < 0.0f) u = 0.0f;
  if (u > 1.0f) u = 1.0f;
  uint32_t duty = (uint32_t)(u * PWM_MAX + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_PWM, duty);
#else
  ledcWrite(PWM_CH, duty);
#endif
}

// Brake: the lever switch pulls PIN_BRAKE to GND. Held for BRAKE_HOLD_MS after
// release so switch bounce cannot flicker the motor back on.
// Nothing connected -> pull-up reads HIGH -> no brake.
const uint32_t BRAKE_HOLD_MS = 200;
bool brakeActive = false;
uint32_t brakeSinceMs = 0;
bool updateBrake(uint32_t nowMs) {
  if (digitalRead(PIN_BRAKE) == LOW) {
    brakeActive = true;
    brakeSinceMs = nowMs;
  } else if (brakeActive && nowMs - brakeSinceMs >= BRAKE_HOLD_MS) {
    brakeActive = false;
  }
  return brakeActive;
}
ModeButton modeButton;

void readPower() {
  if (!inaOk) { iBatt = 0; vBatt = 0; return; }
  // A failed I2C read comes back as i = -1 LSB (-0.00125 A) and v = 0.
  // Keep the last good values instead, so one bad read doesn't zero the
  // duty limit and reset the PI integrator. After 50 bad reads in a row, give up.
  static int badReads = 0;
#if USE_INA226
  int16_t rawShunt = 0, rawBus = 0;
  bool ok = ina226Read(0x01, rawShunt) && ina226Read(0x02, rawBus);
  float i = (rawShunt * 2.5e-6f - SHUNT_OFFSET) / SHUNT_OHMS;   // shunt LSB 2.5 uV -> amps (Juan's cal)
  float v = (uint16_t)rawBus * 1.25e-3f * BUS_GAIN + BUS_OFFSET;  // bus LSB 1.25 mV -> volts
  bool bad = !ok;
#else
  float i = ina.readCurrent() / 1000.0f;     // mA -> A
  float v = ina.readBusVoltage() / 1000.0f;  // mV -> V
  bool bad = (v < 0.5f && i < 0.0f && i > -0.003f);
#endif
  if (bad) {
    if (++badReads > 50) { iBatt = 0; vBatt = 0; }
    return;
  }
  badReads = 0;
  iBatt = i;
  vBatt = v;
}

void stopAll() {
  state = RunState::Stopped;
  openLoopThrottle = manualIRef = iRef = 0;
  currentLoop.reset();
  currentLoop.clearTrip();
  assistLaw.reset();
  writeThrottle(0);
}

// ---------------- Mode button ----------------
void pollModeButton() {
  // Debounce + Off -> Static -> Dynamic -> Off cycling live in ModeButton (control.h, tested on the laptop).
  bool pressed = digitalRead(PIN_MODE_BUTTON) == LOW;
  if (modeButton.update(pressed, millis())) {
    mode = modeButton.mode();
    if (mode == Mode::Off) stopAll(); else state = RunState::Assist;
  }
  // LED: off / solid (static) / blinking (dynamic)
  bool led = mode == Mode::Static || (mode == Mode::Dynamic && (millis() / 250) % 2);
  digitalWrite(PIN_MODE_LED, led);
}

// ---------------- Demo settings (d on / d off, and at boot) ----------------
void setDemo(bool on) {
    demoMode = on;
    stopAll(); mode = Mode::Off; modeButton.set(mode);
    assistLaw.params().kGrade = demoMode ? DEMO_KGRADE : bikeKGrade;
    currentLoop.params().iMax = demoMode ? DEMO_IMAX : bikeIMax;
    currentLoop.params().iTrip = demoMode ? DEMO_ITRIP : bikeITrip;
    currentLoop.params().vMotorMax = demoMode ? DEMO_VMOTOR : bikeVMotor;
    currentLoop.params().rampPerSec = demoMode ? DEMO_RAMP : bikeRamp;
    grade.params().useImu = !demoMode;
    fakeSpeed = demoMode; fakeSpeedKmh = demoMode ? DEMO_WALK_KMH : 0; fakeDistM = 0;
    Serial.printf("# TRAIL DEMO %s: grade from barometer only, kGrade %.2f A/%%, iMax %.1f A, iTrip %.1f A, speed %s\n",
                  demoMode ? "ON" : "OFF", assistLaw.params().kGrade, currentLoop.params().iMax,
                  currentLoop.params().iTrip, fakeSpeed ? "FAKE 4 km/h" : "wheel sensor");
    Serial.printf("# speed cap: motor <= %.1f V avg, ramp %.2f/s\n",
                  currentLoop.params().vMotorMax, currentLoop.params().rampPerSec);
    if (demoMode) Serial.println("# next: m dynamic, then f 2 (fixed torque). Grade needs ~15 m of walking to start.");
}

// ---------------- Serial commands ----------------
void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char c = line.charAt(0);
  String arg = line.substring(1);
  arg.trim();
  if (c == 't') { state = RunState::OpenLoop; openLoopThrottle = arg.toFloat(); }
  else if (c == 'i') { state = RunState::CurrentRef; manualIRef = arg.toFloat(); }
  else if (c == 's') { stopAll(); mode = Mode::Off; modeButton.set(mode); }
  else if (c == 'z') {
    energy.reset();
    fakeDistM = 0;
    portENTER_CRITICAL(&wheelMux);
    wheel.resetDistance();
    portEXIT_CRITICAL(&wheelMux);
  }
  else if (c == 'n') { SdLogger::newFile(); }
  else if (c == 'f') {
    fakeTorque = arg != "off";
    fakeTorqueNm = fakeTorque ? arg.toFloat() : 0;
  } else if (c == 'h') {
    fakeGrade = arg != "off";
    fakeGradePct = fakeGrade ? arg.toFloat() : 0;
  } else if (c == 'v') {
    fakeSpeed = arg != "off";
    fakeSpeedKmh = fakeSpeed ? arg.toFloat() : 0;
  } else if (c == 'x') {                       // x 4 = cap motor at 4 V (slower), x 8 = faster
    float vm = arg.toFloat();
    if (vm >= 1.0f && vm <= 24.0f) currentLoop.params().vMotorMax = vm;
    Serial.printf("# speed cap: motor <= %.1f V avg\n", currentLoop.params().vMotorMax);
  } else if (c == 'd') {
    setDemo(arg == "on");
  } else if (c == 'l') {
    grade.relevel();
    Serial.println("# re-leveling IMU: keep the bike still for 2 s");
  } else if (c == '?') {
    Serial.printf("# SD: %s %s (dropped rows %lu)\n", SdLogger::ok() ? "OK" : "NOT OK",
                  SdLogger::fileName(), (unsigned long)SdLogger::droppedRows());
    Serial.printf("# BLE: %s, fresh=%d, torque=%.2f N*m, cadence=%.1f rpm, rx=%lu lost=%lu%s\n",
                  torque.connected ? "connected" : "searching", torque.fresh, torque.torqueNm,
                  torque.cadenceRpm, (unsigned long)torque.received, (unsigned long)torque.lost, fakeTorque ? " [FAKE ON]" : "");
    Serial.printf("# wheel: %.1f km/h, %.3f km\n", wheelSpeedKmh(), wheelDistanceKm());
    Serial.printf("# grade: %.1f %% (baro %.1f %%, imu %.1f %%), alt %.2f m, %.0f Pa, level offset %.2f deg%s%s\n",
                  sensors.gradePct, grade.baroGradePct(), grade.imuGradePct(), grade.altitudeM(),
                  GradeSensors::pressurePa(), grade.levelOffsetDeg(), grade.leveled() ? "" : " [LEVELING]",
                  fakeGrade ? " [FAKE ON]" : "");
  }
  else if (c == 'g') {
    int sp = arg.indexOf(' ');
    currentLoop.params().kp = arg.substring(0, sp).toFloat();
    currentLoop.params().ki = arg.substring(sp + 1).toFloat();
  } else if (c == 'm') {
    mode = arg == "static" ? Mode::Static : arg == "dynamic" ? Mode::Dynamic : Mode::Off;
    modeButton.set(mode);
    if (mode == Mode::Off) stopAll(); else state = RunState::Assist;
  }
  Serial.printf("# ok: %s  (kp=%.4f ki=%.3f)\n", line.c_str(), currentLoop.params().kp,
                currentLoop.params().ki);
}

// ---------------- Loops ----------------
void outerLoop() {
  // Rider torque + cadence from the crank node (BLE). Stale -> zeros + not fresh.
  torque = TorqueBle::read();
  if (fakeTorque) {
    sensors.torqueNm = fakeTorqueNm;
    sensors.torqueFresh = true;
    sensors.pedaling = true;
  } else {
    sensors.torqueNm = torque.torqueNm;
    sensors.torqueFresh = torque.fresh;
    sensors.pedaling = torque.pedaling;
  }
  if (fakeSpeed) fakeDistM += fakeSpeedKmh / 3.6f * (OUTER_MS / 1000.0f);
  sensors.speedKmh = fakeSpeed ? fakeSpeedKmh : wheelSpeedKmh();
  float distM = fakeSpeed ? fakeDistM : wheelDistanceKm() * 1000.0f;
  // Road grade (Caitlyn), uphill positive. 10 Hz is plenty for hills.
  static int gradeTick = 0;
  if (++gradeTick >= GRADE_EVERY) {
    gradeTick = 0;
    float ax = NAN, ay = NAN, az = NAN;
    GradeSensors::readAccel(ax, ay, az);   // ignored in trail demo (useImu = false): hand-carried board
    grade.update(GradeSensors::altitudeM(), ax, ay, az, distM,
                 GRADE_EVERY * OUTER_MS / 1000.0f);
  }
  sensors.gradePct = fakeGrade ? fakeGradePct : grade.gradePct();
  sensors.brake = brakeActive;
  if (state == RunState::Assist) iRef = assistLaw.update(mode, sensors, OUTER_MS / 1000.0f);
}

void innerLoop() {
  readPower();
  bool brake = updateBrake(millis());
  float dt = INNER_MS / 1000.0f;

  if (state == RunState::OpenLoop) {
    // Bench only: still respect brake and over-current.
    throttle = (brake || iBatt > currentLoop.params().iTrip) ? 0.0f : openLoopThrottle;
  } else if (state == RunState::CurrentRef) {
    throttle = currentLoop.update(manualIRef, iBatt, vBatt, !brake, dt);
    iRef = manualIRef;
  } else if (state == RunState::Assist) {
    throttle = currentLoop.update(iRef, iBatt, vBatt, !brake, dt);
  } else {
    throttle = 0;
  }
  writeThrottle(throttle);

  // STUCK-ON DETECTOR (Dec 6): motor current while we command ZERO throttle means the
  // MOSFET is shorted or the motor is wired around it. Firmware cannot stop that -- warn loudly.
  static uint8_t stuckCount = 0;
  static uint32_t lastStuckMsg = 0;
  bool currentNoCommand = (throttle == 0.0f) && (iBatt > 0.5f || iBatt < -0.5f);
  stuckCount = currentNoCommand ? (stuckCount < 255 ? stuckCount + 1 : 255) : 0;
  if (stuckCount >= 5 && millis() - lastStuckMsg > 1000) {
    lastStuckMsg = millis();
    Serial.printf("# !!! FAULT: %.1f A flowing with ZERO throttle -> MOSFET stuck ON or motor bypasses it. CUT BATTERY NOW\n", iBatt);
  }
  energy.add(vBatt, iBatt, sensors.speedKmh / 3.6f, dt);
}

void logRow() {
  LogRow r;
  r.t = millis() / 1000.0f;
  r.iRef = iRef; r.iBatt = iBatt; r.throttle = throttle;
  r.speedKmh = sensors.speedKmh; r.gradePct = sensors.gradePct;
  r.wh = energy.wh(); r.vBatt = vBatt;
  r.torqueNm = sensors.torqueNm; r.cadenceRpm = fakeTorque ? 0 : torque.cadenceRpm;
  r.distKm = wheelDistanceKm();
  r.mode = (uint8_t)mode; r.tripped = currentLoop.tripped();
  r.torqueFresh = sensors.torqueFresh; r.brake = sensors.brake;
  SdLogger::log(r);
}

void printLog() {
  // CSV: same columns the laptop scripts expect (plus a few extras)
  Serial.printf("%.2f,%.3f,%.3f,%.3f,%.4f,%.2f,%.2f,%.4f,%d,%.2f,%d\n", millis() / 1000.0f, iRef,
                iBatt, iBatt, throttle, sensors.speedKmh, sensors.gradePct, energy.wh(), (int)mode,
                vBatt, currentLoop.tripped());
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_MODE_BUTTON, INPUT_PULLUP);
  pinMode(PIN_MODE_LED, OUTPUT);
  pinMode(PIN_BRAKE, INPUT_PULLUP);
  setupPwm();
  writeThrottle(0);                                      // motor off before anything else

  Wire.begin(PIN_SDA, PIN_SCL);
#if USE_INA226
  Serial.println("# probing INA226 at 0x40...");
  delay(50);
  inaOk = ina226Begin();
  Serial.println(inaOk ? "# INA226 found (Juan cal: 2.095 mOhm, -9.47 uV offset)" : "# INA226 NOT found - check wiring / address 0x40 (running anyway)");
#else
  inaOk = ina.begin();
  if (inaOk) {
    ina.setAveragingCount(INA260_COUNT_4);               // light filtering, still fast
    ina.setCurrentConversionTime(INA260_TIME_1_1_ms);
    ina.setVoltageConversionTime(INA260_TIME_1_1_ms);
  }
  Serial.println(inaOk ? "# INA260 found" : "# INA260 NOT found - check wiring (running anyway)");
#endif

  bikeKGrade = assistLaw.params().kGrade;
  bikeIMax = currentLoop.params().iMax;
  bikeITrip = currentLoop.params().iTrip;
  bikeVMotor = currentLoop.params().vMotorMax;
  bikeRamp = currentLoop.params().rampPerSec;
  GradeSensors::begin();                                 // same I2C bus as the INA260
  Serial.println("# grade: keep the bike still on LEVEL ground for 2 s (IMU zero)");

  pinMode(PIN_HALL, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL), hallIsr, FALLING);

  sdOk = SdLogger::begin(PIN_SD_CS);
  Serial.println(sdOk ? "# SD card OK - logging to /ride_NNN.csv" : "# SD card NOT found - not logging");

  TorqueBle::begin();
  Serial.println("# BLE: searching for torque node");
  setDemo(BOOT_DEMO);                                    // also clears any trip
  mode = BOOT_MODE; modeButton.set(mode);
  if (mode != Mode::Off) state = RunState::Assist;
  Serial.printf("# boot: demo %s, mode %d (no laptop needed)\n", BOOT_DEMO ? "ON" : "OFF", (int)mode);
  Serial.println("t,i_ref,i_batt,i_motor,throttle,speed_kmh,grade_pct,wh,mode,v_batt,tripped");
}

void loop() {
  static uint32_t tIn = 0, tOut = 0, tPrint = 0;
  uint32_t now = millis();
  handleSerial();
  pollModeButton();
  if (now - tOut >= OUTER_MS) { tOut = now; outerLoop(); }
  if (now - tIn >= INNER_MS) { tIn = now; innerLoop(); }
  if (now - tPrint >= PRINT_MS) { tPrint = now; printLog(); logRow(); }
}
