// control.cpp -- see control.h. Pure C++, no Arduino dependencies.
#include "control.h"

static inline float clampf(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}
static inline float minf(float a, float b) { return a < b ? a : b; }
static inline float maxf(float a, float b) { return a > b ? a : b; }

float CurrentLoop::update(float iRef, float iMeas, float vBatt, bool enable, float dt) {
  // 1. Over-current trip: something is wrong (stall, short). Latch until cleared.
  if (iMeas > p_.iTrip || iMeas < -p_.iTrip) tripped_ = true;   // either direction (Dec 6: -39 A never tripped)

  // 2. Hard stop: brake, fault, mode off, or nothing requested.
  if (!enable || tripped_ || iRef <= 0.0f) {
    reset();
    return 0.0f;
  }

  // 3. Limits for this step.
  float target = minf(iRef, p_.iMax);                                   // current cap
  float uMax = vBatt > 1.0f ? minf(1.0f, p_.vMotorMax / vBatt) : 0.0f;  // keep motor <= 24 V avg
  float du = p_.rampPerSec * dt;                                         // soft start / slew limit

  // 4. PI law.
  float err = target - iMeas;
  float integCandidate = clampf(integ_ + p_.ki * err * dt, 0.0f, uMax);
  float u = p_.kp * err + integCandidate;

  // 5. Apply saturation and slew limit.
  u = clampf(u, 0.0f, uMax);
  u = clampf(u, throttle_ - du, throttle_ + du);

  // 6. Anti-windup by back-calculation: keep the integrator consistent with
  //    the output we actually applied, so it never "charges up" while limited.
  integ_ = clampf(u - p_.kp * err, 0.0f, uMax);

  throttle_ = u;
  return u;
}

float AssistLaw::update(Mode mode, const AssistInputs& in, float dt) {
  float target = 0.0f;

  bool allowed = (mode != Mode::Off) && in.pedaling && !in.brake;
  if (mode == Mode::Dynamic && !in.torqueFresh) allowed = false;  // BLE dropout -> no assist

  if (allowed) {
    if (mode == Mode::Static) {
      target = p_.iStatic;
    } else {
      target = p_.kTorque * maxf(in.torqueNm, 0.0f) + p_.kGrade * maxf(in.gradePct, 0.0f);
    }
    // Speed taper: full assist below (vCut - taper), zero at vCut.
    float phi = clampf((p_.vCutKmh - in.speedKmh) / p_.taperKmh, 0.0f, 1.0f);
    target *= phi;
  }

  // Brake: drop immediately. Otherwise rate-limit up and down.
  if (in.brake) {
    iRef_ = 0.0f;
  } else {
    float up = p_.rampUpAps * dt, down = p_.rampDownAps * dt;
    iRef_ = clampf(target, iRef_ - down, iRef_ + up);
  }
  return iRef_;
}

bool ModeButton::update(bool pressed, uint32_t nowMs) {
  if (pressed != raw_) {            // raw level changed: restart the steadiness timer
    raw_ = pressed;
    rawSinceMs_ = nowMs;
    return false;
  }
  if (raw_ != stable_ && nowMs - rawSinceMs_ >= debounceMs_) {
    stable_ = raw_;
    if (stable_) {                  // a clean press (not the release) advances the mode
      mode_ = mode_ == Mode::Off ? Mode::Static : mode_ == Mode::Static ? Mode::Dynamic : Mode::Off;
      return true;
    }
  }
  return false;
}
