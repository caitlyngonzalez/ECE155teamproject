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
//   r        clear a LATCHED over-current fault (motor stays OFF; battery re-stabilizes, then m dynamic)
//   ?        status: SD file, BLE link, speed, grade, startup supervisor
//
// STARTUP (Dec 7): the motor always boots OFF. It arms BOOT_MODE automatically only after
// 10 s of valid battery voltage/current, fresh torque data, zero torque and brake released,
// and gives assist only on a NEW pedal push. t / i / m / button cannot skip these checks.
#include <Wire.h>
#include "control.h"
#include "sensors.h"
#include "sd_logger.h"
#include "torque_ble.h"
#include "grade.h"           // Caitlyn: grade estimate (pure C++, tested in pc_sim/test_grade.cpp)
#include "grade_sensors.h"   // Caitlyn: BMP390 + MPU-6050 on the shared I2C bus

// Startup supervisor states (Dec 7). Defined up here, before the first function, because the
// Arduino IDE auto-generates function prototypes (e.g. for supName(Sup)) at that point.
enum class Sup { WaitPower, Stabilizing, Ready, Arming, Armed, Active, Fault };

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
// Dec 7: the motor always boots OFF; BOOT_MODE is armed by the startup supervisor only after
// SUP_STABLE_MS of valid battery readings + torque/brake checks (see "STARTUP / POWER SUPERVISOR").
const bool BOOT_DEMO = true;        // true = trail demo limits (1.2 A). false = full bike settings (8 A, real wheel sensor)
const Mode BOOT_MODE = Mode::Dynamic;  // Mode::Off = no automatic start; wait for button/serial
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

// Dec 7: the bad-read counter is now global (was a static inside readPower) and
// powerSampleFresh says whether THIS call got a real new sample, so the startup
// supervisor can tell a fresh reading from a held-over last-good value.
int powerBadReads = 0;           // consecutive failed INA reads
bool powerSampleFresh = false;   // true only if the latest readPower() read the sensor successfully
void readPower() {
  powerSampleFresh = false;
  if (!inaOk) { iBatt = 0; vBatt = 0; return; }
  // A failed I2C read comes back as i = -1 LSB (-0.00125 A) and v = 0.
  // Keep the last good values instead, so one bad read doesn't zero the
  // duty limit and reset the PI integrator. After 50 bad reads in a row, give up.
  int &badReads = powerBadReads;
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
    if (badReads < 30000) badReads++;
    if (badReads > 50) { iBatt = 0; vBatt = 0; }
    return;
  }
  badReads = 0;
  powerSampleFresh = true;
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

// Zero the PWM NOW without clearing an over-current trip (stopAll() clears it, so the
// supervisor below never uses stopAll() on a fault path).
void safeStop() {
  state = RunState::Stopped;
  mode = Mode::Off;                       // `mode` = what is actually running
  openLoopThrottle = manualIRef = iRef = throttle = 0;
  currentLoop.reset();
  assistLaw.reset();
  writeThrottle(0);
}

// =====================================================================================
// STARTUP / POWER SUPERVISOR (Dec 7)
// Automates the procedure that worked by hand: boot OFF -> battery on -> let it settle
// -> m dynamic. Why: in Assist state CurrentLoop::update() runs every 10 ms and checks
// |I| > iTrip even when i_ref = 0, so the (suspected) inrush into the 1000 uF capacitor
// when the battery is switched on latched `tripped`. In OFF/Stopped the current loop
// is not called, so the inrush passes harmlessly. The supervisor keeps the controller in
// Stopped (PWM = 0) until the battery has read valid and quiet for SUP_STABLE_MS.
// Over-current protection is NOT relaxed: once the motor can run, the current loop's
// trip is exactly as before, and a trip is latched here until the user sends "r".
//
//   WAIT_POWER --valid V and I--> STABILIZING --10 s continuous--> READY
//   READY --mode requested--> ARMING --fresh torque, torque ~0, brake off, 0.5 s--> ARMED
//   ARMED --new pedal torque--> ACTIVE (assist)
//   any invalid power reading -> PWM 0, back to WAIT_POWER (timer restarts)
//   any over-current          -> FAULT (latched, PWM 0)
// =====================================================================================
// ---- Configuration (battery: full pack measured 28.63 V; limits below ASSUME a 7S pack
//      (4.2 V x 7 = 29.4 V full, 3.0 V x 7 = 21 V empty). Confirm the cell count.) ----
const float    SUP_V_PRESENT       = 5.0f;    // V: below this = battery off / disconnected
const float    SUP_V_MIN           = 21.0f;   // V: lowest pack voltage allowed (startup AND while running)
const float    SUP_V_MAX           = 30.0f;   // V: highest allowed (INA226 bus limit is 36 V)
const float    SUP_V_SETTLE        = 0.5f;    // V: max drift during stabilization, else the timer restarts
const float    SUP_I_IDLE_MAX      = 0.5f;    // A: |I| allowed while the motor is commanded OFF
const uint32_t SUP_STABLE_MS       = 10000;   // continuous valid readings needed before assist may arm
const int      SUP_RUN_BAD_READS   = 3;       // failed INA reads in a row tolerated once stable (3 = 30 ms)
const uint32_t SUP_OC_PERSIST_MS   = 100;     // |I| > iTrip for this long with PWM = 0 -> real short, latch
const float    ARM_TORQUE_ZERO_NM  = 0.5f;    // |torque| <= this counts as "zero" (crank node sends 0 below 0.3)
const uint32_t ARM_ZERO_HOLD_MS    = 500;     // arming conditions must hold this long
const float    ARM_START_TORQUE_NM = 1.0f;    // a NEW pedal torque >= this unlocks assist after arming
const uint32_t ARM_TORQUE_LOST_MS  = 1000;    // torque stale this long while armed -> disarm, re-arm needed
const uint32_t SUP_INA_RETRY_MS    = 5000;    // retry INA226 detection while it is missing
const uint32_t SUP_STATUS_MS       = 1000;    // diagnostic print period

Sup sup = Sup::WaitPower;          // (enum Sup is defined near the top of the file)
Mode requestedMode = Mode::Off;     // what the rider/laptop asked for (BOOT_MODE at power-on)
bool faultLatched = false;          // over-current fault: only "r" (or an ESP32 reset) clears it
const char* supReason = "boot";
uint32_t supSinceMs = 0;            // when the current state (or the stabilization timer) started
float supVRef = 0;                  // voltage at the start of stabilization (drift check)
bool ocPending = false; uint32_t ocSinceMs = 0;
bool armHolding = false; uint32_t armSinceMs = 0;
bool torqueLost = false; uint32_t torqueLostSinceMs = 0;
uint32_t lastStatusMs = 0, lastInaRetryMs = 0;

const char* modeName(Mode m) { return m == Mode::Static ? "STATIC" : m == Mode::Dynamic ? "DYNAMIC" : "OFF"; }
const char* supName(Sup s) {
  switch (s) {
    case Sup::WaitPower: return "WAITING FOR BATTERY";
    case Sup::Stabilizing: return "STABILIZING";
    case Sup::Ready: return "READY";
    case Sup::Arming: return "ARMING";
    case Sup::Armed: return "ARMED";
    case Sup::Active: return "ACTIVE";
    default: return "FAULT";
  }
}

void supEnter(Sup s, const char* why) {
  sup = s; supReason = why; supSinceMs = millis();
  armHolding = false; torqueLost = false;
  lastStatusMs = millis();                       // next periodic status one period from now
  switch (s) {
    case Sup::WaitPower:
      Serial.printf("# STARTUP: motor OFF (PWM 0) - waiting for valid battery power (%s)\n", why); break;
    case Sup::Stabilizing:
      Serial.printf("# STARTUP: battery detected %.2f V, %.3f A - stabilizing %.1f s, motor stays OFF\n",
                    vBatt, iBatt, SUP_STABLE_MS / 1000.0f); break;
    case Sup::Ready:
      Serial.printf("# READY: battery stable (%.2f V). %s\n", vBatt, requestedMode == Mode::Off
                    ? "Motor OFF - send m dynamic / m static or press the button to arm." : "Arming next."); break;
    case Sup::Arming:
      Serial.printf("# ARMING %s: need fresh torque data, rider torque ~0 (<= %.1f N*m), brake released\n",
                    modeName(requestedMode), ARM_TORQUE_ZERO_NM); break;
    case Sup::Armed:
      Serial.printf("# ARMED %s: assist starts on the next pedal torque >= %.1f N*m\n",
                    modeName(mode), ARM_START_TORQUE_NM); break;
    case Sup::Active:
      Serial.printf("# ASSIST ACTIVE (%s)\n", modeName(mode)); break;
    case Sup::Fault:
      Serial.printf("# !!! FAULT LATCHED: %s. PWM 0. Motor stays OFF until you send r (or reset the ESP32).\n", why); break;
  }
}

void latchFault(const char* why) {
  faultLatched = true;
  safeStop();
  requestedMode = Mode::Off; modeButton.set(Mode::Off);
  supEnter(Sup::Fault, why);
}

// nullptr = latest INA226 sample is acceptable, else the reason it is not.
// strict (startup): a single failed read is invalid. Otherwise SUP_RUN_BAD_READS are tolerated.
const char* powerProblem(bool strict, bool requireIdle) {
  if (!inaOk) return "INA226 not found";
  if (strict ? !powerSampleFresh : powerBadReads > SUP_RUN_BAD_READS) return "INA226 read failed";
  if (vBatt < SUP_V_PRESENT) return "no battery voltage";
  if (vBatt < SUP_V_MIN) return "battery voltage LOW";
  if (vBatt > SUP_V_MAX) return "battery voltage HIGH";
  if (requireIdle && fabsf(iBatt) > SUP_I_IDLE_MAX) return "current not idle with motor OFF";
  return nullptr;
}

void supStatus(uint32_t now) {
  uint32_t period = (sup == Sup::Ready || sup == Sup::Fault) ? 5 * SUP_STATUS_MS : SUP_STATUS_MS;
  if (sup == Sup::Active || now - lastStatusMs < period) return;
  lastStatusMs = now;
  switch (sup) {
    case Sup::WaitPower:
      Serial.printf("# startup: WAITING FOR BATTERY (%s)  v=%.2f V i=%.3f A\n", supReason, vBatt, iBatt); break;
    case Sup::Stabilizing: {
      uint32_t el = now - supSinceMs;
      float left = el >= SUP_STABLE_MS ? 0.0f : (SUP_STABLE_MS - el) / 1000.0f;
      Serial.printf("# startup: STABILIZING %.1f s remaining  v=%.2f V i=%.3f A\n", left, vBatt, iBatt); break;
    }
    case Sup::Ready:
      Serial.printf("# READY, motor OFF (requested %s)  v=%.2f V\n", modeName(requestedMode), vBatt); break;
    case Sup::Arming:
      Serial.printf("# ARMING %s: waiting - %s (torque %.2f N*m, fresh %d, brake %d)\n", modeName(requestedMode),
                    supReason, sensors.torqueNm, sensors.torqueFresh, brakeActive); break;
    case Sup::Armed:
      Serial.printf("# ARMED %s: waiting for pedal torque >= %.1f N*m (now %.2f)\n", modeName(mode),
                    ARM_START_TORQUE_NM, sensors.torqueNm); break;
    case Sup::Fault:
      Serial.printf("# FAULT LATCHED (%s) - motor OFF. Send r to clear.\n", supReason); break;
    default: break;
  }
}

// Called every inner-loop tick (100 Hz) AFTER readPower()/updateBrake() and BEFORE the
// throttle is computed, so any shutdown it decides takes effect in the same 10 ms tick.
void superviseStartup(bool brake) {
  uint32_t now = millis();

  // 1. Latched fault: hold PWM at zero no matter what. Nothing here ever clears it.
  if (faultLatched) {
    if (state != RunState::Stopped) safeStop();
    supStatus(now);
    return;
  }
  if (currentLoop.tripped()) { latchFault("over-current trip (|I| > iTrip) in current loop"); return; }

  // 2. With PWM at zero the only legitimate current spike is capacitor inrush, which
  //    lasts far less than SUP_OC_PERSIST_MS. A current above iTrip that persists with
  //    the motor commanded OFF is a genuine fault (e.g. shorted MOSFET): latch it.
  if (state == RunState::Stopped && powerSampleFresh) {
    if (fabsf(iBatt) > currentLoop.params().iTrip) {
      if (!ocPending) { ocPending = true; ocSinceMs = now; }
      else if (now - ocSinceMs >= SUP_OC_PERSIST_MS) {
        latchFault("sustained over-current with PWM = 0 (MOSFET shorted? CUT BATTERY)"); return;
      }
    } else {
      ocPending = false;
    }
  } else if (state != RunState::Stopped) {
    ocPending = false;
  }

  // 3. Battery / sensor validity. Any problem -> PWM 0 immediately, timer restarts.
  bool startup = (sup == Sup::WaitPower || sup == Sup::Stabilizing);
  const char* prob = powerProblem(startup, startup);
  if (prob) {
    if (state != RunState::Stopped || mode != Mode::Off) {
      safeStop();
      Serial.printf("# SAFE STOP: %s (v=%.2f V, i=%.3f A) -> PWM 0\n", prob, vBatt, iBatt);
    }
    if (sup != Sup::WaitPower) supEnter(Sup::WaitPower, prob);
    supReason = prob;
    if (!inaOk && now - lastInaRetryMs >= SUP_INA_RETRY_MS) {   // e.g. INA226 powered from the buck
      lastInaRetryMs = now;
#if USE_INA226
      inaOk = ina226Begin();
#else
      inaOk = ina.begin();
#endif
      Serial.println(inaOk ? "# INA sensor found on retry" : "# INA sensor still not found");
    }
    supStatus(now);
    return;
  }

  // 4. Reading is valid: advance the state machine.
  switch (sup) {
    case Sup::WaitPower:
      // The stabilization timer starts HERE, at the first valid battery reading (not at boot).
      supVRef = vBatt;
#if USE_INA226
      ina226Write(0x00, 0x4327);   // re-apply the SAME averaging config, in case the INA226 was re-powered
#endif
      supEnter(Sup::Stabilizing, "battery detected");
      break;

    case Sup::Stabilizing:
      if (fabsf(vBatt - supVRef) > SUP_V_SETTLE) {
        Serial.printf("# STARTUP: voltage still moving (%.2f -> %.2f V), stabilization timer restarted\n", supVRef, vBatt);
        supVRef = vBatt; supSinceMs = now;
      } else if (now - supSinceMs >= SUP_STABLE_MS) {
        supEnter(Sup::Ready, "stable");
      }
      break;

    case Sup::Ready:
      if (requestedMode != Mode::Off && state == RunState::Stopped) supEnter(Sup::Arming, "mode requested");
      break;

    case Sup::Arming: {
      if (requestedMode == Mode::Off) { supEnter(Sup::Ready, "mode off"); break; }
      const char* wait = !sensors.torqueFresh ? "no fresh torque data"
                       : brake ? "brake applied"
                       : fabsf(sensors.torqueNm) > ARM_TORQUE_ZERO_NM ? "rider torque not zero"
                       : fabsf(iBatt) > SUP_I_IDLE_MAX ? "current not idle"
                       : nullptr;
      if (wait) { armHolding = false; supReason = wait; }
      else if (!armHolding) { armHolding = true; armSinceMs = now; supReason = "conditions OK, holding"; }
      else if (now - armSinceMs >= ARM_ZERO_HOLD_MS) {
        currentLoop.reset(); assistLaw.reset(); iRef = 0;   // start the loops from zero
        mode = requestedMode;
        state = RunState::Assist;      // current loop + trip check run; i_ref held at 0 until ACTIVE
        supEnter(Sup::Armed, "armed");
      }
      break;
    }

    case Sup::Armed:
    case Sup::Active:
      // Short BLE dropouts are already handled by AssistLaw (stale torque -> i_ref ramps to 0).
      // A long loss disarms, so assist only returns after fresh data, zero torque and a new push.
      if (!sensors.torqueFresh) {
        if (!torqueLost) { torqueLost = true; torqueLostSinceMs = now; }
        else if (now - torqueLostSinceMs >= ARM_TORQUE_LOST_MS) {
          safeStop();
          supEnter(Sup::Arming, "torque data lost");
          break;
        }
      } else {
        torqueLost = false;
      }
      if (sup == Sup::Armed && sensors.torqueFresh && !brake && sensors.torqueNm >= ARM_START_TORQUE_NM)
        supEnter(Sup::Active, "new torque input");
      break;

    default: break;
  }
  supStatus(now);
}

// Every mode change (serial "m", "s", the button) goes through here. It never enables the
// motor directly: it only sets the target; the supervisor arms when all checks pass.
void requestMode(Mode m) {
  if (faultLatched && m != Mode::Off) {
    modeButton.set(Mode::Off);
    Serial.println("# REJECTED: over-current fault latched, motor stays OFF. Send r to clear first.");
    return;
  }
  if (m == requestedMode && m != Mode::Off && (sup == Sup::Armed || sup == Sup::Active)) return;  // already running
  requestedMode = m;
  modeButton.set(m);
  if (state != RunState::Stopped || mode != Mode::Off) safeStop();   // any change disarms first (PWM 0)
  if (sup == Sup::Ready || sup == Sup::Arming || sup == Sup::Armed || sup == Sup::Active)
    supEnter(m == Mode::Off ? Sup::Ready : Sup::Arming, "mode request");
  else if (m != Mode::Off && !faultLatched)
    Serial.printf("# %s requested: arms automatically after %.0f s of stable battery\n", modeName(m), SUP_STABLE_MS / 1000.0f);
  if (m == Mode::Off) Serial.println("# motor OFF - automatic start disabled until m static / m dynamic / button");
}

// Bench commands t / i may only drive the motor once the battery is stable and no fault is latched.
bool manualDriveAllowed() {
  if (faultLatched) { Serial.println("# REJECTED: fault latched. Send r first."); return false; }
  if (sup == Sup::WaitPower || sup == Sup::Stabilizing) {
    Serial.println("# REJECTED: battery not stabilized yet - motor stays OFF"); return false;
  }
  requestedMode = Mode::Off; modeButton.set(Mode::Off);   // bench control replaces assist
  if (state != RunState::Stopped || mode != Mode::Off) safeStop();
  if (sup != Sup::Ready) supEnter(Sup::Ready, "bench command");
  return true;
}

// ---------------- Mode button ----------------
void pollModeButton() {
  // Debounce + Off -> Static -> Dynamic -> Off cycling live in ModeButton (control.h, tested on the laptop).
  // Dec 7: the button now only REQUESTS a mode; the supervisor decides when it may run.
  bool pressed = digitalRead(PIN_MODE_BUTTON) == LOW;
  if (modeButton.update(pressed, millis())) requestMode(modeButton.mode());
  // LED: off / solid (static) / blinking (dynamic) while armed or assisting.
  // Dec 7: fast blink = fault latched; short flash once a second = waiting/stabilizing/arming.
  bool led;
  if (faultLatched) led = (millis() / 100) % 2;
  else if (sup == Sup::Armed || sup == Sup::Active)
    led = mode == Mode::Static || (mode == Mode::Dynamic && (millis() / 250) % 2);
  else led = requestedMode != Mode::Off && (millis() % 1000) < 100;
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
  // Dec 7: t / i / m / s / d all go through the startup supervisor (cannot bypass it).
  if (c == 't') { if (manualDriveAllowed()) { state = RunState::OpenLoop; openLoopThrottle = arg.toFloat(); } }
  else if (c == 'i') { if (manualDriveAllowed()) { state = RunState::CurrentRef; manualIRef = arg.toFloat(); } }
  else if (c == 's') { stopAll(); requestMode(Mode::Off); }
  else if (c == 'r') {                         // clear a latched over-current fault (motor stays OFF)
    if (!faultLatched) Serial.println("# no fault latched");
    else {
      faultLatched = false;
      stopAll();                               // also clears the current loop's trip flag
      requestedMode = Mode::Off; modeButton.set(Mode::Off);
      supEnter(Sup::WaitPower, "fault cleared by user - battery must re-stabilize");
      Serial.println("# fault cleared. Motor OFF; after re-stabilizing send m dynamic to arm.");
    }
  }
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
    setDemo(arg == "on");                      // stops the motor and sets mode Off (as before)
    requestMode(Mode::Off);                    // ... and keeps the supervisor in step: no auto re-arm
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
    Serial.printf("# startup: %s (%s), requested %s, running %s, fault %d, v=%.2f V i=%.3f A\n",
                  supName(sup), supReason, modeName(requestedMode), modeName(mode), faultLatched, vBatt, iBatt);
  }
  else if (c == 'g') {
    int sp = arg.indexOf(' ');
    currentLoop.params().kp = arg.substring(0, sp).toFloat();
    currentLoop.params().ki = arg.substring(sp + 1).toFloat();
  } else if (c == 'm') {
    requestMode(arg == "static" ? Mode::Static : arg == "dynamic" ? Mode::Dynamic : Mode::Off);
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
  if (state == RunState::Assist) {
    iRef = assistLaw.update(mode, sensors, OUTER_MS / 1000.0f);
    if (sup != Sup::Active) { assistLaw.reset(); iRef = 0; }   // ARMED: no assist until a new pedal push
  }
}

void innerLoop() {
  readPower();
  bool brake = updateBrake(millis());
  float dt = INNER_MS / 1000.0f;
  superviseStartup(brake);     // Dec 7: may force Stopped (PWM 0) in this same tick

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

  // Dec 7: latch an over-current in the SAME tick it happens, so no serial command
  // (s / m off / d call stopAll(), which clears the loop's flag) can erase it first.
  if (!faultLatched) {
    if (currentLoop.tripped()) latchFault("over-current trip (|I| > iTrip) in current loop");
    else if (state == RunState::OpenLoop && powerSampleFresh && fabsf(iBatt) > currentLoop.params().iTrip)
      latchFault("over-current (|I| > iTrip) in open-loop bench mode");
  }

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
  r.mode = (uint8_t)mode; r.tripped = currentLoop.tripped() || faultLatched;
  r.torqueFresh = sensors.torqueFresh; r.brake = sensors.brake;
  SdLogger::log(r);
}

void printLog() {
  // CSV: same columns the laptop scripts expect (plus a few extras)
  Serial.printf("%.2f,%.3f,%.3f,%.3f,%.4f,%.2f,%.2f,%.4f,%d,%.2f,%d\n", millis() / 1000.0f, iRef,
                iBatt, iBatt, throttle, sensors.speedKmh, sensors.gradePct, energy.wh(), (int)mode,
                vBatt, (int)(currentLoop.tripped() || faultLatched));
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
  // Dec 7: ALWAYS boot with the motor OFF and PWM 0. BOOT_MODE is only the TARGET: the
  // startup supervisor arms it after the battery has read valid for SUP_STABLE_MS and the
  // torque/brake checks pass (no laptop needed). Same path with USB or buck power.
  safeStop();
  requestedMode = BOOT_MODE; modeButton.set(requestedMode);
  supEnter(Sup::WaitPower, "boot");
  Serial.printf("# boot: demo %s, motor OFF. Auto-start target: %s (after %.0f s of stable battery)\n",
                BOOT_DEMO ? "ON" : "OFF", modeName(requestedMode), SUP_STABLE_MS / 1000.0f);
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
