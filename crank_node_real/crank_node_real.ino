// crank_node_real.ino -- REAL crank torque over Bluetooth (Juan's HX711 + Gladys's BLE).
//
// Board: XIAO_ESP32C3.  Tools > USB CDC On Boot > Enabled (GPIO20 is HX711 SCK).
// Library: "HX711 Arduino Library" by Bogdan Necula (bogde).
// Wiring (Juan's): HX711 VCC->3V3, GND->GND, DT->D10 (GPIO10), SCK->D7 (GPIO20).
//
// Sends the same 8-byte packet as crank_node_test (torque_packet.h) at 20 Hz.
// The main ESP32 firmware needs NO changes.
//
// Serial commands (115200, type + Enter):
//   t            tare: crank UNLOADED and still (also runs automatically at boot)
//   c <kg> <m>   calibrate: hang <kg> on the crank at <m> metres from the axle,
//                hold still, then send e.g. "c 2 0.10"
//   i            invert sign (if pushing shows negative torque)
//   s            status: raw counts, torque, calibration
// Calibration is lost on reset: after "c", copy the printed COUNTS_PER_NM value
// into the constant below and re-upload so it sticks.
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include "HX711.h"
#include "torque_packet.h"

#if defined(ARDUINO_USB_CDC_ON_BOOT) && !ARDUINO_USB_CDC_ON_BOOT
#error "Set Tools > USB CDC On Boot > Enabled (GPIO20 is HX711 SCK)."
#endif

// ---------------- Settings ----------------
constexpr uint8_t HX711_DOUT_PIN = 10;   // D10
constexpr uint8_t HX711_SCK_PIN  = 20;   // D7
float COUNTS_PER_NM = 17461.7f;         // calibrated Dec 4: motor 0.35 kg at 0.21 m (0.72 N*m). 0 = uncalibrated
bool  invertSign    = false;           // from calibration (invert=1), false if torque are is on non-drive side, true if on drive side
constexpr float COAST_NM     = 0.3f;     // below this = coasting (sends 0). Noise is ~0.1 N*m
constexpr float PEDAL_RPM    = 60.0f;    // no cadence sensor yet: send 60 rpm while torque > COAST_NM
constexpr uint8_t AVG_N      = 3;        // moving average of HX711 samples (10 SPS -> ~0.1 s lag)
constexpr uint16_t TARE_N    = 15;       // ~1.5 s at 10 SPS
constexpr uint32_t HX_TIMEOUT_MS = 700;  // no sample this long -> sensor not OK
const uint32_t SEND_MS = 50;             // 20 Hz BLE packets

// ---------------- HX711 state ----------------
HX711 scale;
bool hxStarted = false;
uint32_t lastSampleMs = 0;
int32_t baseline = 0; bool baselineValid = false;
uint16_t tareLeft = 0; int64_t tareSum = 0;
uint8_t settleLeft = 0;
int32_t avgBuf[AVG_N]; uint8_t avgIdx = 0, avgCount = 0; int64_t avgSum = 0;
int32_t lastRaw = 0; int32_t lastDelta = 0;   // filtered counts from baseline
// calibration capture
bool calibrating = false; float calNm = 0; uint16_t calLeft = 0; int64_t calSum = 0;

// ---------------- BLE ----------------
BLECharacteristic* ch = nullptr;
volatile bool clientConnected = false;
uint16_t seq = 0;
class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { clientConnected = true; }
  void onDisconnect(BLEServer* s) override { clientConnected = false; s->startAdvertising(); }
};

void startTare() {
  tareLeft = TARE_N; tareSum = 0;
  Serial.println("# Taring: keep the crank UNLOADED and still...");
}

int32_t avgPush(int32_t x) {
  if (avgCount == AVG_N) avgSum -= avgBuf[avgIdx]; else avgCount++;
  avgBuf[avgIdx] = x; avgSum += x; avgIdx = (avgIdx + 1) % AVG_N;
  return (int32_t)(avgSum / avgCount);
}

void pollHx711() {
  uint32_t now = millis();
  if (!hxStarted) {
    if (digitalRead(HX711_DOUT_PIN) == LOW) {           // HX711 present, data ready
      scale.begin(HX711_DOUT_PIN, HX711_SCK_PIN, 128);
      hxStarted = true; lastSampleMs = now; settleLeft = 6;
      Serial.println("# HX711 detected.");
      startTare();
    }
    return;
  }
  if (!scale.is_ready()) return;                        // never block
  int32_t raw = (int32_t)scale.read();
  lastSampleMs = now; lastRaw = raw;
  if (settleLeft) { settleLeft--; return; }
  if (tareLeft) {
    tareSum += raw;
    if (--tareLeft == 0) {
      baseline = (int32_t)(tareSum / TARE_N); baselineValid = true;
      avgCount = avgIdx = 0; avgSum = 0;
      Serial.printf("# Tare done. Baseline = %ld counts\n", (long)baseline);
    }
    return;
  }
  if (!baselineValid) return;
  lastDelta = avgPush(raw - baseline);
  if (calibrating) {
    calSum += lastDelta;
    if (--calLeft == 0) {
      calibrating = false;
      float counts = (float)calSum / TARE_N;
      if (fabsf(counts) < 100) {
        Serial.println("# Calibration FAILED: almost no change. Is the weight on? Wiring?");
      } else {
        COUNTS_PER_NM = fabsf(counts) / calNm;
        invertSign = counts < 0;                         // make "pushing" positive
        Serial.printf("# Calibrated: COUNTS_PER_NM = %.1f (invert=%d). Put this in the sketch to keep it.\n",
                      COUNTS_PER_NM, invertSign);
      }
    }
  }
}

bool sensorOk() {
  return hxStarted && baselineValid && COUNTS_PER_NM > 0 && (millis() - lastSampleMs) < HX_TIMEOUT_MS;
}
float readTorqueNm() {
  if (!sensorOk()) return 0.0f;
  float nm = lastDelta / COUNTS_PER_NM;
  if (invertSign) nm = -nm;
  return nm > COAST_NM ? nm : 0.0f;                     // coasting / backpedal -> 0
}
float readCadenceRpm() { return readTorqueNm() > 0 ? PEDAL_RPM : 0.0f; }
bool batteryLow() { return false; }

void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n'); line.trim();
  if (line.length() == 0) return;
  char c = line[0];
  if (c == 't') startTare();
  else if (c == 'i') { invertSign = !invertSign; Serial.printf("# invert = %d\n", invertSign); }
  else if (c == 'c') {
    float kg = 0, arm = 0;
    sscanf(line.c_str() + 1, "%f %f", &kg, &arm);
    if (kg <= 0 || arm <= 0 || !baselineValid) { Serial.println("# usage: c <kg> <arm_m>   e.g. c 2 0.10 (tare first)"); return; }
    calNm = kg * 9.81f * arm; calLeft = TARE_N; calSum = 0; calibrating = true;
    Serial.printf("# Calibrating for %.2f N*m: hold the weight still...\n", calNm);
  } else if (c == 's') {
    Serial.printf("# HX711 %s | raw %ld | baseline %ld | delta %ld counts | COUNTS_PER_NM %.1f | invert %d | torque %.2f N*m | BLE %s\n",
                  !hxStarted ? "NOT FOUND" : (millis() - lastSampleMs < HX_TIMEOUT_MS ? "OK" : "NOT RESPONDING"),
                  (long)lastRaw, (long)baseline, (long)lastDelta, COUNTS_PER_NM, invertSign,
                  readTorqueNm(), clientConnected ? "connected" : "waiting");
  }
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis(); while (!Serial && millis() - t0 < 3000) delay(10);
  pinMode(HX711_SCK_PIN, OUTPUT); digitalWrite(HX711_SCK_PIN, LOW);
  pinMode(HX711_DOUT_PIN, INPUT_PULLUP);

  BLEDevice::init("ebike-crank");
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());
  BLEService* svc = server->createService(TORQUE_SERVICE_UUID);
  ch = svc->createCharacteristic(TORQUE_CHAR_UUID,
                                 BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  ch->addDescriptor(new BLE2902());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(TORQUE_SERVICE_UUID);
  BLEDevice::startAdvertising();
  Serial.println("# crank node (REAL torque) advertising. Keep crank unloaded for auto-tare.");
  if (COUNTS_PER_NM <= 0) Serial.println("# NOT CALIBRATED: torque sends 0 until you run  c <kg> <arm_m>");
}

void loop() {
  pollHx711();
  handleSerial();

  static uint32_t last = 0;
  if (millis() - last < SEND_MS) return;
  last = millis();

  TorquePacket p;
  p.seq = seq++;
  p.torqueNm = readTorqueNm();
  p.cadenceRpm = readCadenceRpm();
  p.flags = (sensorOk() ? TORQUE_FLAG_OK : 0) | (batteryLow() ? TORQUE_FLAG_BATT_LOW : 0);
  uint8_t buf[TORQUE_PACKET_LEN];
  encodeTorquePacket(p, buf);
  ch->setValue(buf, TORQUE_PACKET_LEN);
  if (clientConnected) ch->notify();

  if (p.seq % 10 == 0)   // 2 Hz
    Serial.printf("torque %.2f N*m  delta %ld counts  %s%s\n", p.torqueNm, (long)lastDelta,
                  clientConnected ? "connected" : "waiting for bike", sensorOk() ? "" : "  [sensor not OK]");
}
