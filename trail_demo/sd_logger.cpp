// sd_logger.cpp -- see sd_logger.h
#include <Arduino.h>
#include <SD.h>
#include <SPI.h>
#include "sd_logger.h"

namespace {
QueueHandle_t queue = nullptr;
File file;
char name[20] = "";
volatile bool started = false;
volatile bool writeOk = false;
volatile bool wantNewFile = false;
uint32_t dropped = 0;   // only written by the control loop

const char* HEADER =
    "t,i_ref,i_batt,i_motor,throttle,speed_kmh,grade_pct,wh,mode,v_batt,tripped,"
    "torque_nm,cadence_rpm,dist_km,torque_fresh,brake\n";

bool openNext() {
  if (file) file.close();
  for (int n = 1; n < 1000; ++n) {
    snprintf(name, sizeof(name), "/ride_%03d.csv", n);
    if (!SD.exists(name)) {
      file = SD.open(name, FILE_WRITE);
      if (!file) return false;
      file.print(HEADER);
      file.flush();
      return true;
    }
  }
  return false;   // card full of ride files
}

void task(void*) {
  writeOk = openNext();
  uint32_t lastFlush = millis();
  LogRow r;
  char line[200];
  for (;;) {
    if (wantNewFile) { wantNewFile = false; writeOk = openNext(); }
    if (xQueueReceive(queue, &r, pdMS_TO_TICKS(200)) == pdTRUE && file) {
      // i_motor column = i_batt for now (we measure battery current; see README)
      int n = snprintf(line, sizeof(line),
                       "%.2f,%.3f,%.3f,%.3f,%.4f,%.2f,%.2f,%.4f,%u,%.2f,%u,%.2f,%.1f,%.4f,%u,%u\n",
                       r.t, r.iRef, r.iBatt, r.iBatt, r.throttle, r.speedKmh, r.gradePct, r.wh,
                       r.mode, r.vBatt, r.tripped, r.torqueNm, r.cadenceRpm, r.distKm,
                       r.torqueFresh, r.brake);
      writeOk = file.write((const uint8_t*)line, n) == (size_t)n;
    }
    // Flush once a second: if power is cut you lose at most ~1 s of data.
    if (file && millis() - lastFlush > 1000) { file.flush(); lastFlush = millis(); }
  }
}
}  // namespace

namespace SdLogger {
bool begin(int csPin) {
  if (!SD.begin(csPin)) return false;
  queue = xQueueCreate(64, sizeof(LogRow));            // ~6 s of rows at 10 Hz
  if (!queue) return false;
  // Core 0, low priority: never competes with the control loop (core 1).
  xTaskCreatePinnedToCore(task, "sdlog", 6144, nullptr, 1, nullptr, 0);
  started = true;
  return true;
}
void log(const LogRow& row) {
  if (!started) return;
  if (xQueueSend(queue, &row, 0) != pdTRUE) dropped++;  // 0 = never wait
}
void newFile() { wantNewFile = true; }
bool ok() { return started && writeOk; }
const char* fileName() { return name; }
uint32_t droppedRows() { return dropped; }
}  // namespace SdLogger
