// torque_ble.cpp -- see torque_ble.h. Uses the BLE library built into the
// ESP32 Arduino core (no extra install).
#include <Arduino.h>
#include <BLEDevice.h>
#include "sensors.h"
#include "torque_ble.h"

namespace {
BLEUUID serviceUuid(TORQUE_SERVICE_UUID);
BLEUUID charUuid(TORQUE_CHAR_UUID);

TorqueLink torqueLink;                                  // freshness + packet loss logic (sensors.h)
portMUX_TYPE linkMux = portMUX_INITIALIZER_UNLOCKED;

BLEClient* client = nullptr;
BLEAdvertisedDevice* found = nullptr;
volatile bool doConnect = false;
volatile bool connected = false;

void onNotify(BLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  uint32_t now = millis();
  portENTER_CRITICAL(&linkMux);
  torqueLink.onMessage(data, (int)len, now);
  portEXIT_CRITICAL(&linkMux);
}

class ClientCb : public BLEClientCallbacks {
  void onConnect(BLEClient*) override {}
  void onDisconnect(BLEClient*) override { connected = false; }
};

class ScanCb : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (dev.haveServiceUUID() && dev.isAdvertisingService(serviceUuid)) {
      BLEDevice::getScan()->stop();
      if (found) delete found;
      found = new BLEAdvertisedDevice(dev);
      doConnect = true;
    }
  }
};

bool connectToNode() {
  if (!client) {
    client = BLEDevice::createClient();
    client->setClientCallbacks(new ClientCb());
  }
  if (!client->connect(found)) return false;
  BLERemoteService* svc = client->getService(serviceUuid);
  BLERemoteCharacteristic* ch = svc ? svc->getCharacteristic(charUuid) : nullptr;
  if (!ch || !ch->canNotify()) { client->disconnect(); return false; }
  ch->registerForNotify(onNotify);
  connected = true;
  return true;
}

void task(void*) {
  BLEScan* scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new ScanCb());
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  for (;;) {
    if (!connected) {
      if (doConnect) {
        doConnect = false;
        Serial.println(connectToNode() ? "# BLE: torque node connected"
                                       : "# BLE: connect failed, rescanning");
      } else {
        scan->start(3, false);          // blocks this task (not the control loop) for <= 3 s
        scan->clearResults();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}
}  // namespace

namespace TorqueBle {
void begin() {
  BLEDevice::init("ebike-main");
  xTaskCreatePinnedToCore(task, "torqueble", 8192, nullptr, 1, nullptr, 0);
}

TorqueReading read() {
  uint32_t now = millis();
  TorqueReading r;
  portENTER_CRITICAL(&linkMux);
  r.fresh = torqueLink.fresh(now);
  r.torqueNm = torqueLink.torqueNm(now);
  r.cadenceRpm = torqueLink.cadenceRpm(now);
  r.pedaling = torqueLink.pedaling(now);
  r.received = torqueLink.received();
  r.lost = torqueLink.lost();
  portEXIT_CRITICAL(&linkMux);
  r.connected = connected;
  return r;
}
}  // namespace TorqueBle
