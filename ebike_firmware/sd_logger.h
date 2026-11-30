// sd_logger.h -- writes ride data to the microSD card as CSV.
//
// Why a separate task: an SD write occasionally takes 10-100 ms. If the
// control loop waited for that, the motor would get no throttle updates for
// that long. Instead the control loop drops each row into a queue (instant)
// and a low-priority task on the other CPU core writes them to the card.
//
// One file per ride: /ride_001.csv, /ride_002.csv, ... (new file at every
// power-up, or with the serial command "n"). Columns match plot.py.
#pragma once
#include <stdint.h>

struct LogRow {
  float t, iRef, iBatt, throttle, speedKmh, gradePct, wh, vBatt;
  float torqueNm, cadenceRpm, distKm;
  uint8_t mode, tripped, torqueFresh, brake;
};

namespace SdLogger {
// Wiring (SPI microSD module): CS=5, SCK=18, MISO=19, MOSI=23, VCC, GND.
bool begin(int csPin = 5);       // false if no card -> logging is skipped, bike still works
void log(const LogRow& row);     // non-blocking; drops the row if the queue is full
void newFile();                  // start a new ride file
bool ok();                       // card present and last write succeeded
const char* fileName();
uint32_t droppedRows();
}
