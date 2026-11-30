// test_sensors.cpp -- checks the speed and torque-link math on the laptop.
//   g++ -std=c++17 -I../ebike_firmware test_sensors.cpp -o test_sensors && ./test_sensors
#include <cmath>
#include <cstdio>
#include "sensors.h"

static int fails = 0;
static void check(bool ok, const char* what) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) fails++;
}
static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

int main() {
  // ---------------- Wheel speed ----------------
  {
    WheelSpeed w;                       // 2.105 m, 1 magnet
    // 20 km/h = 5.556 m/s -> one pulse every 0.3789 s
    uint32_t period = (uint32_t)(2.105f / (20.0f / 3.6f) * 1e6f);
    uint32_t t = 1000000;
    for (int k = 0; k < 10; ++k, t += period) w.onPulse(t);
    uint32_t last = t - period;
    check(near(w.speedKmh(last + 1000), 20.0f, 0.1f), "steady 20 km/h reads 20 km/h");
    check(near(w.distanceKm(), 10 * 2.105f / 1000.0f, 1e-6f), "distance = pulses x circumference");

    // Wheel slows: half a second with no pulse -> estimate must drop below 20
    check(w.speedKmh(last + 760000) < 10.5f, "speed decays when pulses stop coming");
    check(w.speedKmh(last + 2100000) == 0.0f, "no pulse for >2 s -> 0 km/h");

    // Bounce: a second edge 2 ms after a real pulse is ignored
    uint32_t before = w.pulses();
    w.onPulse(last + period);
    w.onPulse(last + period + 2000);
    check(w.pulses() == before + 1, "contact bounce is ignored");

    // micros() wraps around at 2^32 (every ~71 min): still correct
    WheelSpeed w2;
    uint32_t t0 = 0xFFFFFFFFu - 100000;
    w2.onPulse(t0);
    w2.onPulse(t0 + period);            // wraps past zero
    check(near(w2.speedKmh(t0 + period + 1000), 20.0f, 0.1f), "works across micros() wrap-around");

    WheelSpeed w3;
    w3.onPulse(5000000);
    check(w3.speedKmh(5000100) == 0.0f, "one pulse alone is not a speed");
  }

  // ---------------- Torque packet ----------------
  {
    uint8_t buf[TORQUE_PACKET_LEN];
    TorquePacket in = {65534, -12.34f, 72.5f, TORQUE_FLAG_OK}, out;
    encodeTorquePacket(in, buf);
    bool ok = decodeTorquePacket(buf, TORQUE_PACKET_LEN, out);
    check(ok && out.seq == 65534 && near(out.torqueNm, -12.34f, 0.006f) &&
              near(out.cadenceRpm, 72.5f, 0.06f) && out.flags == TORQUE_FLAG_OK,
          "packet encode -> decode round trip");
    check(!decodeTorquePacket(buf, 7, out), "wrong length rejected");
    buf[7] = 99;
    check(!decodeTorquePacket(buf, TORQUE_PACKET_LEN, out), "wrong version rejected");
  }

  // ---------------- Torque link freshness ----------------
  {
    TorqueLink link;
    uint8_t buf[TORQUE_PACKET_LEN];
    check(!link.fresh(0) && link.torqueNm(0) == 0.0f, "no packets yet -> not fresh, torque 0");

    uint32_t now = 1000;
    uint16_t seq = 65530;               // also tests seq wrap-around
    for (int k = 0; k < 10; ++k, now += 50) {
      TorquePacket p = {seq++, 20.0f, 60.0f, TORQUE_FLAG_OK};
      encodeTorquePacket(p, buf);
      link.onMessage(buf, TORQUE_PACKET_LEN, now);
    }
    uint32_t lastRx = now - 50;
    check(link.fresh(lastRx + 100) && near(link.torqueNm(lastRx + 100), 20.0f, 0.01f),
          "20 Hz packets -> fresh, torque 20 N*m");
    check(link.pedaling(lastRx + 100), "60 rpm counts as pedaling");
    check(link.lost() == 0, "no packets lost (across seq wrap)");

    check(!link.fresh(lastRx + 301) && link.torqueNm(lastRx + 301) == 0.0f,
          "300 ms silence -> stale, torque reads 0 (assist off)");

    // Skip 3 sequence numbers -> 3 lost
    TorquePacket p = {(uint16_t)(seq + 3), 20.0f, 60.0f, TORQUE_FLAG_OK};
    encodeTorquePacket(p, buf);
    link.onMessage(buf, TORQUE_PACKET_LEN, lastRx + 400);
    check(link.lost() == 3 && link.fresh(lastRx + 400), "lost packets counted, link fresh again");

    // Sensor reports not-OK (e.g. not calibrated) -> treated as stale
    TorquePacket bad = {(uint16_t)(seq + 4), 20.0f, 60.0f, 0};
    encodeTorquePacket(bad, buf);
    link.onMessage(buf, TORQUE_PACKET_LEN, lastRx + 450);
    check(!link.fresh(lastRx + 450), "sensor-not-OK flag -> no assist");

    TorquePacket slow = {(uint16_t)(seq + 5), 5.0f, 10.0f, TORQUE_FLAG_OK};
    encodeTorquePacket(slow, buf);
    link.onMessage(buf, TORQUE_PACKET_LEN, lastRx + 500);
    check(!link.pedaling(lastRx + 500), "10 rpm is not pedaling");
  }

  std::printf("\n%s (%d failed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
  return fails ? 1 : 0;
}
