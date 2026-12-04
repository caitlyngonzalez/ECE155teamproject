/*
  ============================================================================
  ES 155 – Crank-Arm Torque Sensor: Raw Strain Test (HX711 + XIAO ESP32-C3)
  ============================================================================

  Purpose
  -------
  Stream raw HX711 counts and the signed change from an unloaded baseline so
  you can confirm the full Wheatstone bridge responds when the crank is bent.
  No force/torque calibration yet: units are raw 24-bit ADC counts.

  Hardware
  --------
    HX711 VCC  -> XIAO 3V3
    HX711 GND  -> XIAO GND
    HX711 DT   -> XIAO D10 (GPIO10)
    HX711 SCK  -> XIAO D7  (GPIO20)
    Bridge on HX711 channel A (E+, E-, A+, A-), gain 128.

  Library
  -------
    "HX711 Arduino Library" by Bogdan Necula (bogde), via Library Manager.

  Output (USB serial, 115200)
  ---------------------------
    PLOT mode (default):  RawDelta:<n>,FilteredDelta:<n>
        -> works in the Serial Plotter AND is readable in the Serial Monitor.
    VERBOSE mode:         raw value, baseline, deltas, filter window, real SPS.
        -> for the Serial Monitor only (it would clutter the plotter).

  Serial commands (type a letter + Enter in the Monitor or the Plotter's
  message box):
    t      tare (re-zero) – keep the crank unloaded and still while it runs
    v      toggle VERBOSE / PLOT output
    f      toggle smoothing on/off
    + / -  increase / decrease moving-average window
    s      print status (works in either mode)
    h, ?   help
  ============================================================================
*/

#include <Arduino.h>
#include "HX711.h"

// USB CDC must be on, otherwise "Serial" goes to the UART pins, and the
// UART RX pin is GPIO20, which this project uses as HX711 SCK.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && !ARDUINO_USB_CDC_ON_BOOT
#error "Set Tools > USB CDC On Boot > Enabled (Serial must use the USB port; GPIO20 is HX711 SCK)."
#endif

// ----------------------------------------------------------------------------
// Pin assignments (raw GPIO numbers, so we don't depend on Dx macros)
// ----------------------------------------------------------------------------
constexpr uint8_t HX711_DOUT_PIN = 10;  // XIAO D10
constexpr uint8_t HX711_SCK_PIN  = 20;  // XIAO D7

// ----------------------------------------------------------------------------
// HX711 configuration
// ----------------------------------------------------------------------------
// The HX711 output rate is set in HARDWARE by its RATE pin (LOW = 10 SPS,
// HIGH = 80 SPS). Software cannot change it. Most breakout boards tie RATE to
// GND, giving 10 SPS. Set this to match your board; it sizes the timeouts,
// settling time, tare length and default filter window. The sketch measures
// the real rate and warns you if it doesn't match.
constexpr uint8_t HX711_RATE_SPS = 10;   // 10 or 80
static_assert(HX711_RATE_SPS == 10 || HX711_RATE_SPS == 80,
              "HX711_RATE_SPS must be 10 or 80 (hardware RATE pin setting)");

constexpr uint8_t HX711_GAIN = 128;      // Channel A, +/-20 mV range at 5 V AVDD

constexpr int32_t ADC_MAX = 8388607;     //  2^23 - 1 (positive full scale)
constexpr int32_t ADC_MIN = -8388608;    // -2^23     (negative full scale)

// ----------------------------------------------------------------------------
// Smoothing (moving average of RawDelta)
// ----------------------------------------------------------------------------
// A moving average of N samples delays the signal by about (N-1)/2 samples.
//   10 SPS, N=3 -> ~0.1 s delay     80 SPS, N=8 -> ~0.044 s delay
constexpr uint8_t MAX_FILTER_WINDOW = 64;
uint8_t filterWindow  = (HX711_RATE_SPS == 80) ? 8 : 3;
bool    filterEnabled = true;

// ----------------------------------------------------------------------------
// Tare / settling
// ----------------------------------------------------------------------------
constexpr uint16_t TARE_SAMPLES   = (HX711_RATE_SPS == 80) ? 80 : 15; // ~1-1.5 s
// After power-up/reset the HX711 needs ~400 ms (10 SPS) or ~50 ms (80 SPS) to
// settle; that is 4 conversions either way. Discard a few extra to be safe.
constexpr uint8_t  SETTLE_SAMPLES = 6;

// ----------------------------------------------------------------------------
// Output options
// ----------------------------------------------------------------------------
// Print only every Nth sample. 1 = print every sample (fine at 10 or 80 SPS
// over USB). Raise it if you add heavier processing later.
constexpr uint8_t PRINT_EVERY_N = 1;

// Flip this if you'd rather have "pedal pushed down" show as positive without
// swapping the A+/A- wires.
constexpr bool INVERT_SIGN = false;

// ----------------------------------------------------------------------------
// Fault detection
// ----------------------------------------------------------------------------
constexpr uint32_t SAMPLE_PERIOD_MS = 1000UL / HX711_RATE_SPS;
// No new conversion for 5 sample periods (+ margin) = HX711 not responding.
constexpr uint32_t TIMEOUT_MS       = SAMPLE_PERIOD_MS * 5 + 100;
constexpr uint32_t ERROR_REPEAT_MS  = 2000;  // don't spam the same error
// Real 24-bit readings always jitter; this many identical values in a row
// means the data line is stuck (e.g., HX711 unpowered or DOUT shorted).
constexpr uint16_t STUCK_COUNT      = 30;

// ----------------------------------------------------------------------------
// Global state
// ----------------------------------------------------------------------------
HX711 scale;

bool     hxStarted     = false;  // begin() has been called
bool     hxFault       = false;  // currently in timeout fault
uint32_t lastSampleMs  = 0;
uint32_t lastErrorMs   = 0;
uint32_t lastSatMs     = 0;
uint32_t lastStuckMs   = 0;

bool     verboseMode   = false;  // false = PLOT mode (default)
uint8_t  printCounter  = 0;
uint32_t droppedLines  = 0;      // lines skipped because USB buffer was full

// Baseline / tare
bool     baselineValid = false;
int32_t  baseline      = 0;
uint8_t  settleLeft    = 0;
uint16_t tareLeft      = 0;
int64_t  tareSum       = 0;
double   tareSumSq     = 0;      // for noise estimate (relative to first sample)
int32_t  tareRef       = 0;
int32_t  tareMin       = 0, tareMax = 0;
uint16_t tareN         = 0;

// Moving-average ring buffer
int32_t  fBuf[MAX_FILTER_WINDOW];
uint8_t  fIdx   = 0;
uint8_t  fCount = 0;
int64_t  fSum   = 0;

// Fault helpers
int32_t  lastRaw    = 0;
uint16_t sameCount  = 0;

// Measured sample rate
uint32_t rateWindowStart = 0;
uint16_t rateCount       = 0;
float    measuredSps     = 0.0f;
bool     rateChecked     = false;

// Latest values (for status)
int32_t  lastRawDelta      = 0;
int32_t  lastFilteredDelta = 0;

// ----------------------------------------------------------------------------
// Moving average
// ----------------------------------------------------------------------------
void filterReset() {
  fIdx = 0;
  fCount = 0;
  fSum = 0;
}

int32_t filterPush(int32_t x) {
  if (fCount == filterWindow) {
    fSum -= fBuf[fIdx];          // drop the oldest sample
  } else {
    fCount++;                    // still filling the window
  }
  fBuf[fIdx] = x;
  fSum += x;
  fIdx = (fIdx + 1) % filterWindow;
  return (int32_t)(fSum / fCount);
}

// ----------------------------------------------------------------------------
// Tare
// ----------------------------------------------------------------------------
void startTare() {
  tareLeft  = TARE_SAMPLES;
  tareSum   = 0;
  tareSumSq = 0;
  tareN     = 0;
  if (verboseMode || !baselineValid) {
    Serial.printf("# Taring: keep the crank UNLOADED and still (%u samples)...\n",
                  TARE_SAMPLES);
  }
}

void tareAccumulate(int32_t raw) {
  if (tareN == 0) {
    tareRef = raw;
    tareMin = tareMax = raw;
  }
  int32_t d = raw - tareRef;
  tareSum   += raw;
  tareSumSq += (double)d * (double)d;
  if (raw < tareMin) tareMin = raw;
  if (raw > tareMax) tareMax = raw;
  tareN++;

  if (--tareLeft == 0) {
    baseline      = (int32_t)(tareSum / tareN);
    baselineValid = true;
    filterReset();

    // Noise estimate: standard deviation and peak-to-peak during tare.
    double meanD = (double)(tareSum - (int64_t)tareRef * tareN) / tareN;
    double var   = tareSumSq / tareN - meanD * meanD;
    double sd    = var > 0 ? sqrt(var) : 0.0;

    Serial.printf("# Tare done. Baseline = %ld counts | noise: SD = %.0f, "
                  "p-p = %ld counts\n",
                  (long)baseline, sd, (long)(tareMax - tareMin));
    if (baseline > ADC_MAX * 0.9 || baseline < ADC_MIN * 0.9) {
      Serial.println("# WARNING: baseline is near ADC full scale. The bridge is "
                     "badly unbalanced or a wire is open.");
    }
  }
}

// ----------------------------------------------------------------------------
// Output
// ----------------------------------------------------------------------------
// Print a data line only if the USB transmit buffer has room, so a slow or
// closed serial port can never stall sampling.
void printData(int32_t raw, int32_t rawDelta, int32_t filtDelta) {
  char line[128];
  int n;
  if (verboseMode) {
    n = snprintf(line, sizeof(line),
                 "raw=%9ld  base=%9ld  RawDelta=%8ld  Filtered=%8ld  "
                 "win=%u%s  %.1f SPS\n",
                 (long)raw, (long)baseline, (long)rawDelta, (long)filtDelta,
                 filterWindow, filterEnabled ? "" : "(off)", measuredSps);
  } else {
    // Serial Plotter format: "Label:value,Label:value"
    n = snprintf(line, sizeof(line), "RawDelta:%ld,FilteredDelta:%ld\n",
                 (long)rawDelta, (long)filtDelta);
  }
  if (n <= 0) return;
  if (Serial.availableForWrite() >= n) {
    Serial.write((const uint8_t *)line, n);
  } else {
    droppedLines++;
  }
}

void printHelp() {
  Serial.println("# Commands: t=tare  v=verbose/plot  f=filter on/off  "
                 "+/-=filter window  s=status  h=help");
}

void printStatus() {
  Serial.printf("# STATUS: HX711 %s | configured %u SPS, measured %.1f SPS | "
                "baseline %ld%s\n",
                !hxStarted ? "not found" : (hxFault ? "NOT RESPONDING" : "OK"),
                HX711_RATE_SPS, measuredSps, (long)baseline,
                baselineValid ? "" : " (not set)");
  Serial.printf("#         filter %s, window %u (~%.0f ms delay) | mode %s | "
                "RawDelta %ld, FilteredDelta %ld | dropped lines %lu\n",
                filterEnabled ? "on" : "off", filterWindow,
                (filterWindow - 1) * 500.0f / HX711_RATE_SPS,
                verboseMode ? "VERBOSE" : "PLOT",
                (long)lastRawDelta, (long)lastFilteredDelta,
                (unsigned long)droppedLines);
}

// Rate-limited error printing (errors print in both modes).
bool errorDue(uint32_t &lastMs, uint32_t now) {
  if (now - lastMs >= ERROR_REPEAT_MS || lastMs == 0) {
    lastMs = now;
    return true;
  }
  return false;
}

// ----------------------------------------------------------------------------
// Serial commands
// ----------------------------------------------------------------------------
void handleSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    switch (c) {
      case 't': case 'T':
        if (hxStarted && !hxFault) startTare();
        else Serial.println("# Cannot tare: HX711 not responding.");
        break;
      case 'v': case 'V':
        verboseMode = !verboseMode;
        Serial.printf("# Output mode: %s\n", verboseMode ? "VERBOSE (Serial Monitor)"
                                                         : "PLOT (Serial Plotter)");
        break;
      case 'f': case 'F':
        filterEnabled = !filterEnabled;
        filterReset();
        if (verboseMode) Serial.printf("# Filter %s\n", filterEnabled ? "ON" : "OFF");
        break;
      case '+': case '=':
        if (filterWindow < MAX_FILTER_WINDOW) { filterWindow++; filterReset(); }
        if (verboseMode) Serial.printf("# Filter window = %u\n", filterWindow);
        break;
      case '-': case '_':
        if (filterWindow > 1) { filterWindow--; filterReset(); }
        if (verboseMode) Serial.printf("# Filter window = %u\n", filterWindow);
        break;
      case 's': case 'S': printStatus(); break;
      case 'h': case 'H': case '?': printHelp(); break;
      default: break;  // ignore CR/LF and anything else
    }
  }
}

// ----------------------------------------------------------------------------
// Per-sample processing
// ----------------------------------------------------------------------------
void processSample(int32_t raw, uint32_t now) {
  // --- Measure the real conversion rate (1 s windows) ---
  rateCount++;
  if (now - rateWindowStart >= 1000) {
    measuredSps = rateCount * 1000.0f / (now - rateWindowStart);
    rateCount = 0;
    rateWindowStart = now;
    if (!rateChecked && baselineValid) {
      rateChecked = true;
      if (fabsf(measuredSps - HX711_RATE_SPS) > 0.3f * HX711_RATE_SPS) {
        Serial.printf("# WARNING: measured %.1f SPS but HX711_RATE_SPS = %u. "
                      "Check the board's RATE pin and update the constant.\n",
                      measuredSps, HX711_RATE_SPS);
      }
    }
  }

  // --- Sanity checks ---
  if (raw >= ADC_MAX || raw <= ADC_MIN) {
    if (errorDue(lastSatMs, now)) {
      Serial.printf("# ERROR: ADC saturated (raw=%ld). Check A+/A- and E+/E- "
                    "wiring; an open bridge arm or loose signal wire does this.\n",
                    (long)raw);
    }
  }
  if (raw == lastRaw) {
    if (++sameCount >= STUCK_COUNT && errorDue(lastStuckMs, now)) {
      Serial.printf("# ERROR: %u identical readings (raw=%ld). HX711 data looks "
                    "frozen: check HX711 VCC/GND and the DT wire.\n",
                    sameCount, (long)raw);
    }
  } else {
    sameCount = 0;
  }
  lastRaw = raw;

  // --- Discard settling samples after power-up / reconnect ---
  if (settleLeft > 0) { settleLeft--; return; }

  // --- Tare in progress: accumulate, don't print ---
  if (tareLeft > 0) { tareAccumulate(raw); return; }

  if (!baselineValid) return;

  // --- Signed change from baseline ---
  int32_t rawDelta = raw - baseline;
  if (INVERT_SIGN) rawDelta = -rawDelta;

  int32_t filtDelta = filterEnabled ? filterPush(rawDelta) : rawDelta;

  lastRawDelta = rawDelta;
  lastFilteredDelta = filtDelta;

  if (++printCounter >= PRINT_EVERY_N) {
    printCounter = 0;
    printData(raw, rawDelta, filtDelta);
  }
}

// ----------------------------------------------------------------------------
// Setup
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);  // USB CDC ignores the number, but keep it consistent
  // Wait up to 3 s for the Serial Monitor so you see the startup messages.
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) { delay(10); }

  // Prepare pins ourselves BEFORE calling scale.begin(). The library's read()
  // waits forever for DOUT to go LOW, so we only call begin() once we've seen
  // the HX711 is actually there (see tryStartHX711).
  pinMode(HX711_SCK_PIN, OUTPUT);
  digitalWrite(HX711_SCK_PIN, LOW);      // SCK high > 60 us powers HX711 down
  pinMode(HX711_DOUT_PIN, INPUT_PULLUP); // a disconnected DT reads HIGH = "busy"

  Serial.println();
  Serial.println("# ==== ES 155 crank strain test: HX711 raw counts ====");
  Serial.printf("# DT=GPIO%u  SCK=GPIO%u  gain=%u  configured rate=%u SPS\n",
                HX711_DOUT_PIN, HX711_SCK_PIN, HX711_GAIN, HX711_RATE_SPS);
  printHelp();
  Serial.println("# Waiting for HX711... keep the crank unloaded for auto-tare.");

  lastSampleMs = millis();
  rateWindowStart = millis();
}

// Non-blocking HX711 detection: called from loop() until the HX711 responds.
void tryStartHX711(uint32_t now) {
  if (digitalRead(HX711_DOUT_PIN) == LOW) {   // HX711 signals "data ready"
    scale.begin(HX711_DOUT_PIN, HX711_SCK_PIN, HX711_GAIN);
    hxStarted    = true;
    lastSampleMs = now;
    settleLeft   = SETTLE_SAMPLES;
    Serial.println("# HX711 detected.");
    startTare();                              // automatic tare at startup
  } else if (now - lastSampleMs > TIMEOUT_MS && errorDue(lastErrorMs, now)) {
    Serial.println("# ERROR: HX711 not responding (DT stays HIGH). Check: VCC->3V3, "
                   "GND, DT->D10, SCK->D7.");
  }
}

// ----------------------------------------------------------------------------
// Main loop: never blocks waiting on the HX711
// ----------------------------------------------------------------------------
void loop() {
  handleSerialCommands();
  uint32_t now = millis();

  if (!hxStarted) {
    tryStartHX711(now);
    return;
  }

  if (scale.is_ready()) {               // non-blocking: DOUT LOW = data ready
    int32_t raw = (int32_t)scale.read(); // returns immediately when ready
    lastSampleMs = now;

    if (hxFault) {                      // recovered from a dropout
      hxFault = false;
      settleLeft = SETTLE_SAMPLES;      // let it settle after re-power
      Serial.println("# HX711 responding again. Baseline kept; send 't' to re-tare.");
    }
    processSample(raw, now);
  } else if (now - lastSampleMs > TIMEOUT_MS) {
    hxFault = true;
    if (errorDue(lastErrorMs, now)) {
      Serial.printf("# ERROR: no HX711 data for %lu ms. Check wiring/power "
                    "(VCC, GND, DT->D10, SCK->D7).\n",
                    (unsigned long)(now - lastSampleMs));
    }
  }
}
