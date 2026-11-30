// sensors.h -- turns raw sensor events into the numbers the assist law needs.
// Pure C++ (no Arduino code), so it is unit-tested on the laptop:
//   pc_sim/test_sensors.cpp
#pragma once
#include <stdint.h>
#include "torque_packet.h"

// ---------------------------------------------------------------------------
// Wheel speed + distance from a Hall sensor (or reed switch) and magnet(s).
// The interrupt only records pulse times; this class does the math.
// ---------------------------------------------------------------------------
struct WheelParams {
  float circumferenceM = 2.105f;   // MEASURE: roll the wheel one turn, measure the line (700x25c ~ 2.105 m)
  int magnets = 1;                 // magnets on the wheel
  uint32_t minPeriodUs = 50000;    // ignore pulses closer than this (bounce). 50 ms = 150 km/h max
  uint32_t timeoutUs = 2000000;    // no pulse for 2 s -> stopped (below ~3.8 km/h)
};

class WheelSpeed {
 public:
  explicit WheelSpeed(const WheelParams& p = WheelParams()) : p_(p) {}

  // Call from the interrupt with micros(). Returns true if the pulse was accepted.
  bool onPulse(uint32_t nowUs) {
    if (count_ > 0) {
      uint32_t dt = nowUs - lastUs_;          // unsigned math handles micros() wrap-around
      if (dt < p_.minPeriodUs) return false;  // bounce / noise
      periodUs_ = dt;
    }
    lastUs_ = nowUs;
    count_++;
    distPulses_++;
    return true;
  }

  // Speed in km/h at time nowUs. Between pulses, if the wheel is slowing, the
  // estimate decays (we know the period is at least the time since the last pulse).
  float speedKmh(uint32_t nowUs) const {
    if (count_ < 2) return 0.0f;
    uint32_t since = nowUs - lastUs_;
    if (since > p_.timeoutUs) return 0.0f;
    uint32_t period = since > periodUs_ ? since : periodUs_;
    float metersPerPulse = p_.circumferenceM / p_.magnets;
    return metersPerPulse / (period * 1e-6f) * 3.6f;
  }

  float distanceKm() const { return distPulses_ * (p_.circumferenceM / p_.magnets) / 1000.0f; }
  uint32_t pulses() const { return count_; }
  void resetDistance() { distPulses_ = 0; }
  WheelParams& params() { return p_; }

 private:
  WheelParams p_;
  uint32_t lastUs_ = 0, periodUs_ = 0, count_ = 0, distPulses_ = 0;
};

// ---------------------------------------------------------------------------
// Torque link: tracks the latest packet from the crank node and whether it is
// fresh. If packets stop (out of range, node battery dead, crash), torque is
// marked stale and the assist law turns dynamic assist OFF.
// ---------------------------------------------------------------------------
struct TorqueLinkParams {
  uint32_t timeoutMs = 300;        // stale after 300 ms without a packet (~6 missed at 20 Hz)
  float pedalingRpm = 15.0f;       // cadence above this counts as pedaling
};

class TorqueLink {
 public:
  TorqueLinkParams& params() { return p_; }

  // Call when a BLE notification arrives.
  void onMessage(const uint8_t* data, int len, uint32_t nowMs) {
    TorquePacket pk;
    if (!decodeTorquePacket(data, len, pk)) { badPackets_++; return; }
    if (received_ > 0) {
      uint16_t gap = (uint16_t)(pk.seq - last_.seq);   // 1 = nothing missed
      if (gap > 1) lostPackets_ += gap - 1;
    }
    last_ = pk;
    lastMs_ = nowMs;
    received_++;
  }

  bool fresh(uint32_t nowMs) const {
    return received_ > 0 && (nowMs - lastMs_) <= p_.timeoutMs && (last_.flags & TORQUE_FLAG_OK);
  }
  // Stale data reads as zero so nothing downstream can act on an old value.
  float torqueNm(uint32_t nowMs) const { return fresh(nowMs) ? last_.torqueNm : 0.0f; }
  float cadenceRpm(uint32_t nowMs) const { return fresh(nowMs) ? last_.cadenceRpm : 0.0f; }
  bool pedaling(uint32_t nowMs) const { return cadenceRpm(nowMs) > p_.pedalingRpm; }
  bool nodeBatteryLow() const { return received_ > 0 && (last_.flags & TORQUE_FLAG_BATT_LOW); }

  uint32_t received() const { return received_; }
  uint32_t lost() const { return lostPackets_; }
  uint32_t bad() const { return badPackets_; }

 private:
  TorqueLinkParams p_;
  TorquePacket last_ = {0, 0, 0, 0};
  uint32_t lastMs_ = 0, received_ = 0, lostPackets_ = 0, badPackets_ = 0;
};
