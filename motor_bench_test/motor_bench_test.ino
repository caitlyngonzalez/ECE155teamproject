// motor_bench_test.ino -- baseline check: type a throttle, the motor spins.
// No PI loop, no assist law. Just: throttle -> DAC -> op-amp -> controller -> motor,
// and the INA260 reports what the supply delivers.
//
// Board: "ESP32 Dev Module". Library: "Adafruit INA260 Library".
// Serial Monitor: 115200 baud, line ending "Newline".
//
// Commands:
//   0.2     set throttle to 20 % (any number 0.0 - 1.0); it ramps there smoothly
//   s or 0  stop immediately
//
// Safety: throttle ramps at 0.5 per second (0 -> full takes 2 s),
//         and cuts to 0 if the INA260 reads more than I_TRIP amps.

#include <Wire.h>
#include <Adafruit_INA260.h>

const int PIN_DAC = 25;           // DAC1 -> MCP6002 pin 3
const int PIN_SIGNAL = 34;        // throttle SIGNAL through the 10k/20k divider
const float RAMP_PER_S = 0.5f;    // throttle units per second
const float I_TRIP = 1.8f;        // A, stop if the supply current goes above this

Adafruit_INA260 ina;
bool inaOk = false;

float target = 0.0f;      // what you typed
float throttle = 0.0f;    // what is actually being output (ramps toward target)
float vBus = 0, iBus = 0, pBus = 0;
uint32_t lastStep = 0, lastPrint = 0;

void setThrottle(float u) {
  dacWrite(PIN_DAC, (int)(u * 255.0f + 0.5f));
}

void setup() {
  setThrottle(0);                 // motor off before anything else
  Serial.begin(115200);
  Wire.begin(21, 22);
  analogSetPinAttenuation(PIN_SIGNAL, ADC_11db);
  inaOk = ina.begin();
  delay(200);
  Serial.println(inaOk ? "# INA260 found" : "# INA260 NOT found - check wiring");
  Serial.println("# Type a throttle 0.0 - 1.0 and press Enter. 's' or 0 = stop.");
  Serial.println("throttle | DAC (V) | signal (V) | supply V | supply I (A) | power (W)");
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
      Serial.printf("# target throttle = %.2f\n", target);
    }
  }

  uint32_t now = millis();

  // ---- 2. Every 10 ms: measure, check safety, ramp the throttle ----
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
      throttle = 0;
      Serial.printf("# !! OVER-CURRENT %.2f A - stopped\n", iBus);
    }

    float step = RAMP_PER_S * dt;
    if (target == 0) {
      throttle = 0;                            // stopping is instant
    } else if (throttle < target) {
      throttle = (throttle + step < target) ? throttle + step : target;
    } else {
      throttle = (throttle - step > target) ? throttle - step : target;
    }
    setThrottle(throttle);
  }

  // ---- 3. Every 250 ms: print ----
  if (now - lastPrint >= 250) {
    lastPrint = now;
    float dacV = throttle * 3.3f;                                    // expected DAC output
    float sigV = analogReadMilliVolts(PIN_SIGNAL) / 1000.0f * 1.5f;  // undo the divider
    Serial.printf("  %4.2f   |  %4.2f   |   %4.2f     |  %5.2f   |   %6.3f     |  %5.2f\n",
                  throttle, dacV, sigV, vBus, iBus, pBus);
  }
}
