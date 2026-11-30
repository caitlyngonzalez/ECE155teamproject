// control.h -- hardware-independent control logic for the e-assist bike.
// Nothing in here touches pins, I2C or Arduino functions, so the same code
// runs on the ESP32 and in the laptop simulation (pc_sim/).
#pragma once
#include <stdint.h>

// ---------------------------------------------------------------------------
// Inner loop: PI controller that makes measured current track a reference.
// Output is the throttle command 0..1 (0 V..5 V on the speed controller).
// ---------------------------------------------------------------------------
struct CurrentLoopParams {
  float kp = 0.045f;         // duty per amp. 20 kHz bench (IRLB8721): 3x the 1 kHz value 0.015 (pc_sim/design_gains.py). Back to 0.015 if PWM_FREQ = 1000
  float ki = 3.75f;          // duty per amp-second. 20 kHz bench: 3x the 1 kHz value 1.25. Back to 1.25 if PWM_FREQ = 1000
  float iMax = 8.0f;         // A, cap on the reference (775 continuous ~8-10 A)
  float iTrip = 14.0f;       // A, measured current that forces an emergency stop
  float vMotorMax = 24.0f;   // V, motor rating; caps duty when the pack is above 24 V
  float rampPerSec = 2.0f;   // max throttle change per second (soft start: 0 to full in 0.5 s)
};

class CurrentLoop {
 public:
  explicit CurrentLoop(const CurrentLoopParams& p = CurrentLoopParams()) : p_(p) {}

  // Call every dt seconds. enable=false (brake, fault, mode off) zeroes output.
  float update(float iRef, float iMeas, float vBatt, bool enable, float dt);

  void reset() { integ_ = 0.0f; throttle_ = 0.0f; }
  float throttle() const { return throttle_; }
  bool tripped() const { return tripped_; }
  void clearTrip() { tripped_ = false; }
  CurrentLoopParams& params() { return p_; }

 private:
  CurrentLoopParams p_;
  float integ_ = 0.0f;
  float throttle_ = 0.0f;
  bool tripped_ = false;
};

// ---------------------------------------------------------------------------
// Outer loop: assist law. Turns rider torque and road grade into a current
// reference: i_ref = kTorque * T + kGrade * max(G, 0), with gating, speed taper
// and a rate limit.
// ---------------------------------------------------------------------------
enum class Mode { Off, Static, Dynamic };

struct AssistParams {
  float kTorque = 0.15f;     // A per N*m of rider crank torque
  float kGrade = 0.60f;      // A per % grade (uphill only)
  float iStatic = 4.0f;      // A, constant assist for the static baseline mode
  float vCutKmh = 25.0f;     // assist reaches zero at this speed
  float taperKmh = 5.0f;     // assist fades linearly over this band below vCut
  float rampUpAps = 10.0f;   // A per second, how fast assist may increase
  float rampDownAps = 40.0f; // A per second, how fast assist may decrease
};

struct AssistInputs {
  float torqueNm;    // averaged rider torque
  float gradePct;    // estimated grade, %
  float speedKmh;    // wheel speed
  bool pedaling;     // cadence above threshold
  bool brake;        // either brake lever pulled
  bool torqueFresh;  // crank torque arrived over BLE within the timeout
};

class AssistLaw {
 public:
  explicit AssistLaw(const AssistParams& p = AssistParams()) : p_(p) {}
  float update(Mode mode, const AssistInputs& in, float dt);  // returns i_ref, A
  void reset() { iRef_ = 0.0f; }
  AssistParams& params() { return p_; }

 private:
  AssistParams p_;
  float iRef_ = 0.0f;
};

// ---------------------------------------------------------------------------
// Mode button: a debounced press cycles Off -> Static -> Dynamic -> Off.
// A raw reading must hold steady for debounceMs before it counts, so contact
// bounce and electrical noise cannot skip a mode.
// ---------------------------------------------------------------------------
class ModeButton {
 public:
  explicit ModeButton(uint32_t debounceMs = 30) : debounceMs_(debounceMs) {}
  // pressed = true while the button is held. Returns true if the mode changed.
  bool update(bool pressed, uint32_t nowMs);
  Mode mode() const { return mode_; }
  void set(Mode m) { mode_ = m; }

 private:
  uint32_t debounceMs_;
  bool raw_ = false, stable_ = false;
  uint32_t rawSinceMs_ = 0;
  Mode mode_ = Mode::Off;
};

// ---------------------------------------------------------------------------
// Brake detector. The brake sensor shorts the controller's throttle signal to
// ground (hardware cutoff). Firmware sees it as: we command throttle, but the
// signal reads ~0 V. Once seen, brake is HELD for holdMs so the PI loop does
// not keep ramping into the shorted line; after that it may probe again.
// ---------------------------------------------------------------------------
struct BrakeParams {
  float minThrottle = 0.15f;   // only judge when commanding > 15 % (0.75 V expected)
  float lowVolts = 0.20f;      // signal below this while commanding = brake
  uint32_t holdMs = 500;       // keep brake asserted at least this long
};

class BrakeDetector {
 public:
  explicit BrakeDetector(const BrakeParams& p = BrakeParams()) : p_(p) {}
  bool update(float throttleCmd, float signalVolts, uint32_t nowMs) {
    if (throttleCmd > p_.minThrottle && signalVolts < p_.lowVolts) {
      active_ = true;
      sinceMs_ = nowMs;
    } else if (active_ && nowMs - sinceMs_ >= p_.holdMs) {
      active_ = false;
    }
    return active_;
  }
  bool active() const { return active_; }

 private:
  BrakeParams p_;
  bool active_ = false;
  uint32_t sinceMs_ = 0;
};

// ---------------------------------------------------------------------------
// Energy meter: integrates battery power into Wh and distance into km.
// ---------------------------------------------------------------------------
class EnergyMeter {
 public:
  void add(float vBatt, float iBatt, float speedMps, float dt) {
    float p = vBatt * iBatt;
    if (p > 0) wh_ += p * dt / 3600.0f;
    meters_ += speedMps * dt;
  }
  float wh() const { return wh_; }
  float km() const { return meters_ / 1000.0f; }
  float whPerKm() const { return meters_ > 10.0f ? wh_ / km() : 0.0f; }
  void reset() { wh_ = 0; meters_ = 0; }

 private:
  float wh_ = 0.0f, meters_ = 0.0f;
};
