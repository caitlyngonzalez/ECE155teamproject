// crank_node_test.ino -- the crank torque node's Bluetooth side (for Juan).
//
// Runs on the XIAO ESP32-C3 (Arduino IDE board: "XIAO_ESP32C3"), or on any
// spare ESP32 for testing. It advertises the torque service and sends one
// 8-byte packet (format in torque_packet.h) every 50 ms = 20 Hz.
//
// Right now it sends a FAKE torque wave so Gladys can test the main ESP32's
// BLE receiver before the strain gauges exist. Juan: replace readTorqueNm()
// and readCadenceRpm() with the real HX711 / cadence code. Nothing else here
// needs to change.
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include "torque_packet.h"

const uint32_t SEND_MS = 50;           // 20 Hz

BLECharacteristic* ch = nullptr;
volatile bool clientConnected = false;
uint16_t seq = 0;

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { clientConnected = true; }
  void onDisconnect(BLEServer* s) override {
    clientConnected = false;
    s->startAdvertising();             // let the bike reconnect
  }
};

// ---- Replace these two with the real sensor code (Juan) -------------------
float readTorqueNm() {
  // Fake pedal strokes: torque peaks twice per crank turn at ~60 rpm.
  float t = millis() / 1000.0f;
  return 20.0f * fabsf(sinf(3.14159f * t));
}
float readCadenceRpm() { return 60.0f; }
bool sensorOk() { return true; }        // false until the HX711 is found and tared
bool batteryLow() { return false; }
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  BLEDevice::init("ebike-crank");
  BLEServer* server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());
  BLEService* svc = server->createService(TORQUE_SERVICE_UUID);
  ch = svc->createCharacteristic(TORQUE_CHAR_UUID,
                                 BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  ch->addDescriptor(new BLE2902());     // lets the bike subscribe to notifications
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(TORQUE_SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("crank node advertising");
}

void loop() {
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

  if (p.seq % 20 == 0)
    Serial.printf("seq %u  torque %.2f N*m  cadence %.1f rpm  %s\n", p.seq, p.torqueNm,
                  p.cadenceRpm, clientConnected ? "connected" : "waiting for bike");
}
