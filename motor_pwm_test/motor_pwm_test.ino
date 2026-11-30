// motor_pwm_test.ino -- baseline check with the MOSFET (IRLZ14 or module): type a duty, the motor spins.
// No PI loop, no assist law. ESP32 PWM (GPIO25) -> MOSFET module -> motor,
// and the INA260 reports what the supply delivers.
//
// Board: "ESP32 Dev Module". Library: "Adafruit INA260 Library".
// Serial Monitor: 115200 baud, line ending "Newline".
//
// Commands:
//   0.2     set duty to 20 % (any number 0.0 - 1.0); it ramps there smoothly
//   s or 0  stop immediately
//
// Safety: duty ramps at 0.5 per second (0 -> full takes 2 s),
//         and cuts to 0 if the INA260 reads more than I_TRIP amps.
//         Keep a 10k pull-down from GPIO25 to GND so the module stays OFF while the ESP32 boots.

#include <Wire.h>
#include <Adafruit_INA260.h>

const int PIN_PWM = 25;           // -> MOSFET module PWM/TRIG input
const uint32_t PWM_FREQ = 1000;   // 1 kHz: gentler switching for the IRLZ14 at 3.3 V gate drive
const uint8_t PWM_BITS = 10;      // duty 0..1023
const uint32_t PWM_MAX = (1u << PWM_BITS) - 1;
const uint8_t PWM_CH = 0;         // only used on ESP32 Arduino core 2.x

const float RAMP_PER_S = 0.5f;    // duty units per second
const float I_TRIP = 1.8f;        // A, stop if the supply current goes above this

Adafruit_INA260 ina;
bool inaOk = false;

float target = 0.0f;      // what you typed
float duty = 0.0f;        // what is actually being output (ramps toward target)
float vBus = 0, iBus = 0, pBus = 0;
uint32_t lastStep = 0, lastPrint = 0;

void setupPwm() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(PWM_CH, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_PWM, PWM_CH);
#endif
}

void setDuty(float u) {
  uint32_t d = (uint32_t)(u * PWM_MAX + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_PWM, d);
#else
  ledcWrite(PWM_CH, d);
#endif
}

void setup() {
  setupPwm();
  setDuty(0);                     // motor off before anything else
  Serial.begin(115200);
  Wire.begin(21, 22);
  inaOk = ina.begin();
  delay(200);
  Serial.println(inaOk ? "# INA260 found" : "# INA260 NOT found - check wiring");
  Serial.println("# Type a duty 0.0 - 1.0 and press Enter. 's' or 0 = stop.");
  Serial.println("duty | motor V avg (V) | supply V | supply I (A) | power (W)");
}

void loop() {
  // ---- 1. Read a command ----
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) {
      if (line == "s") {
        target = 0;
      } else {
        float typed = line.toFloat();          // read first, THEN limit it
        if (typed < 0) typed = 0;
        if (typed > 1) typed = 1;
        target = typed;
      }
      Serial.printf("# target duty = %.2f\n", target);
    }
  }

  uint32_t now = millis();

  // ---- 2. Every 10 ms: measure, check safety, ramp the duty ----
  if (now - lastStep >= 10) {
    float dt = (now - lastStep) / 1000.0f;
    lastStep = now;

    if (inaOk) {
      iBus = ina.readCurrent() / 1000.0f;      // mA -> A
      vBus = ina.readBusVoltage() / 1000.0f;   // mV -> V
      pBus = vBus * iBus;
    }

    if (iBus > I_TRIP) {
      target = 0;
      duty = 0;
      Serial.printf("# !! OVER-CURRENT %.2f A - stopped\n", iBus);
    }

    float step = RAMP_PER_S * dt;
    if (target == 0) {
      duty = 0;                                // stopping is instant
    } else if (duty < target) {
      duty = (duty + step < target) ? duty + step : target;
    } else {
      duty = (duty - step > target) ? duty - step : target;
    }
    setDuty(duty);
  }

  // ---- 3. Every 250 ms: print ----
  if (now - lastPrint >= 250) {
    lastPrint = now;
    float motorV = duty * vBus;                // average voltage the motor sees
    Serial.printf(" %4.2f |     %5.2f       |  %5.2f   |   %6.3f     |  %5.2f\n",
                  duty, motorV, vBus, iBus, pBus);
  }
}
