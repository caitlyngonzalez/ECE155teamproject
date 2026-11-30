// test_safety.cpp -- proves the safety layer, assist gating and mode button
// behave as designed, using the exact firmware code (control.cpp).
//
//   g++ -std=c++17 -I../ebike_firmware test_safety.cpp ../ebike_firmware/control.cpp -o test_safety && ./test_safety
#include <cmath>
#include <cstdio>
#include "control.h"

static int fails = 0;
static void check(bool ok, const char* what) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) fails++;
}

const float DT = 0.01f;     // 100 Hz inner loop
const float VB = 25.2f;     // pack voltage used unless a test says otherwise

// Tiny stand-in for motor + controller: battery current follows K*throttle
// with a 50 ms lag. Enough to close the loop; the real plant is in sim.cpp.
struct ToyPlant {
  float i = 0;
  float step(float u) { i += (25.0f * u - i) * DT / 0.05f; return i; }
};

int main() {
  std::printf("--- Current loop safety layer ---\n");
  {
    CurrentLoop loop;
    float u = loop.update(5.0f, 15.0f, VB, true, DT);             // 15 A > 14 A trip
    check(u == 0.0f && loop.tripped(), "over-current (15 A) trips and zeroes throttle");
    bool stayed = true;
    for (int k = 0; k < 100; ++k) stayed &= loop.update(5.0f, 0.0f, VB, true, DT) == 0.0f;
    check(stayed, "trip is LATCHED: stays off for 1 s even after current drops");
    loop.clearTrip();
    check(loop.update(5.0f, 0.0f, VB, true, DT) > 0.0f, "only clearTrip() (the 's' command) re-arms it");
  }
  {
    CurrentLoop loop;
    ToyPlant p;
    float i = 0;
    for (int k = 0; k < 500; ++k) i = p.step(loop.update(20.0f, i, VB, true, DT));
    check(std::fabs(i - 8.0f) < 0.2f, "asking for 20 A settles at the 8 A cap");
  }
  {
    CurrentLoop loop;
    float vFull = 30.0f, maxU = 0;                                 // pack above 24 V
    for (int k = 0; k < 300; ++k) maxU = std::fmax(maxU, loop.update(8.0f, 0.0f, vFull, true, DT));
    check(maxU <= 24.0f / vFull + 1e-6f, "at 30 V pack, throttle never exceeds 24/30 = 0.80 (motor sees <= 24 V)");
    CurrentLoop loop2;
    float maxU2 = 0;
    for (int k = 0; k < 300; ++k) maxU2 = std::fmax(maxU2, loop2.update(8.0f, 0.0f, 22.0f, true, DT));
    check(maxU2 <= 1.0f && maxU2 > 0.99f, "at 22 V pack the cap is 1.0 (full throttle allowed)");
  }
  {
    CurrentLoop loop;
    float prev = 0, worst = 0;
    for (int k = 0; k < 50; ++k) {
      float u = loop.update(8.0f, 0.0f, VB, true, DT);
      worst = std::fmax(worst, u - prev);
      prev = u;
    }
    check(worst <= 2.0f * DT + 1e-6f, "soft start: throttle rises at most 0.02 per 10 ms (0 to full in 0.5 s)");
  }
  {
    CurrentLoop loop;
    ToyPlant p;
    float i = 0;
    for (int k = 0; k < 200; ++k) i = p.step(loop.update(5.0f, i, VB, true, DT));
    float u = loop.update(5.0f, i, VB, false, DT);                 // brake / fault
    check(u == 0.0f, "enable=false (brake) -> throttle 0 on the SAME step");
    float u2 = loop.update(5.0f, 0.0f, VB, true, DT);
    check(u2 <= 2.0f * DT + 1e-6f, "after brake release it restarts from 0 through the ramp (no jump)");
    check(loop.update(0.0f, 0.0f, VB, true, DT) == 0.0f, "i_ref = 0 -> throttle 0");
  }
  {
    // Anti-windup: motor stalled/unpowered for 3 s while asking for 6 A.
    CurrentLoop loop;
    for (int k = 0; k < 300; ++k) loop.update(6.0f, 0.0f, VB, true, DT);
    float uSat = loop.throttle();
    int steps = 0;                                                  // power returns: current overshoots to 8 A
    while (loop.update(6.0f, 8.0f, VB, true, DT) > uSat - 0.05f && steps < 100) steps++;
    check(steps <= 5, "no windup: after 3 s stalled at full throttle, it backs off within 50 ms of an overshoot");
  }

  std::printf("--- Brake detector ---\n");
  {
    BrakeDetector b;
    check(!b.update(0.10f, 0.0f, 0), "low throttle (10%): 0 V signal is normal, not a brake");
    check(b.update(0.30f, 0.05f, 100), "30% throttle but signal at 0.05 V -> brake");
    check(b.update(0.00f, 0.00f, 400), "still braking 300 ms later (held)");
    check(!b.update(0.00f, 0.00f, 601), "released after the 500 ms hold");
    check(!b.update(0.30f, 1.50f, 700), "30% throttle with 1.5 V signal = normal riding");
  }
  {
    // Whole chain: lever held for 3 s while the loop asks for 5 A.
    CurrentLoop loop;
    BrakeDetector b;
    float u = 0, maxU = 0;
    int probes = 0;
    bool wasZero = true;
    for (int k = 0; k < 300; ++k) {
      uint32_t ms = k * 10;
      float signal = 0.0f;                                          // lever shorts the signal line
      bool brake = b.update(u, signal, ms);
      u = loop.update(5.0f, 0.0f, VB, !brake, DT);
      maxU = std::fmax(maxU, u);
      if (u > 0 && wasZero) probes++;
      wasZero = (u == 0);
    }
    std::printf("      (lever held 3 s: max throttle %.2f, %d short probes)\n", maxU, probes);
    check(maxU <= 0.17f, "lever held: throttle never exceeds the 0.15 detect level (+1 ramp step)");
    check(probes <= 6, "lever held: at most one short probe per ~0.6 s (no chatter)");
  }

  std::printf("--- Assist law gating ---\n");
  {
    AssistLaw a;
    AssistInputs in = {20.0f, 5.0f, 15.0f, true, false, true};     // 20 N*m, 5 % grade, 15 km/h
    float i = 0;
    for (int k = 0; k < 100; ++k) i = a.update(Mode::Dynamic, in, 0.02f);
    check(std::fabs(i - (0.15f * 20 + 0.60f * 5)) < 0.01f, "dynamic: i_ref = 0.15*20 + 0.60*5 = 6.0 A");
    in.brake = true;
    check(a.update(Mode::Dynamic, in, 0.02f) == 0.0f, "brake -> i_ref 0 on the same 20 ms step");
    in.brake = false;
    float up = a.update(Mode::Dynamic, in, 0.02f);
    check(up <= 10.0f * 0.02f + 1e-6f, "after brake: assist returns at <= 10 A/s (no lurch)");

    AssistLaw a2;
    in.torqueFresh = false;
    for (int k = 0; k < 50; ++k) i = a2.update(Mode::Dynamic, in, 0.02f);
    check(i == 0.0f, "dynamic + torque link stale -> no assist");
    i = 0;
    for (int k = 0; k < 50; ++k) i = a2.update(Mode::Static, in, 0.02f);
    check(std::fabs(i - 4.0f) < 0.01f, "static mode does not need the torque link (4 A)");

    AssistLaw a3;
    in = {20.0f, 5.0f, 15.0f, false, false, true};                 // not pedaling
    for (int k = 0; k < 50; ++k) i = a3.update(Mode::Dynamic, in, 0.02f);
    check(i == 0.0f, "not pedaling -> no assist");

    AssistLaw a4;
    in = {20.0f, 5.0f, 25.0f, true, false, true};                  // at 25 km/h
    for (int k = 0; k < 50; ++k) i = a4.update(Mode::Dynamic, in, 0.02f);
    check(i == 0.0f, "25 km/h -> assist fully tapered to 0");
    in.speedKmh = 22.5f;
    for (int k = 0; k < 100; ++k) i = a4.update(Mode::Dynamic, in, 0.02f);
    check(std::fabs(i - 3.0f) < 0.01f, "22.5 km/h -> half assist (3.0 A)");
    check(a4.update(Mode::Off, in, 0.02f) < 3.0f, "mode Off -> assist ramps down");
  }

  std::printf("--- Mode button ---\n");
  {
    ModeButton m;
    uint32_t t = 0;
    auto press = [&](int bounces) {        // bouncy press, hold 200 ms, bouncy release, wait
      for (int k = 0; k < bounces; ++k) { m.update(true, t); t += 2; m.update(false, t); t += 2; }
      for (int k = 0; k < 20; ++k) { m.update(true, t); t += 10; }
      for (int k = 0; k < bounces; ++k) { m.update(false, t); t += 2; m.update(true, t); t += 2; }
      for (int k = 0; k < 20; ++k) { m.update(false, t); t += 10; }
    };
    check(m.mode() == Mode::Off, "starts in Off");
    press(5);
    check(m.mode() == Mode::Static, "1 bouncy press -> Static (bounce ignored)");
    press(5);
    check(m.mode() == Mode::Dynamic, "2nd press -> Dynamic");
    press(5);
    check(m.mode() == Mode::Off, "3rd press -> back to Off");

    ModeButton h;
    for (uint32_t ms = 0; ms < 3000; ms += 10) h.update(true, ms);
    check(h.mode() == Mode::Static, "holding the button 3 s = one press, not many");

    ModeButton g;
    for (uint32_t ms = 0; ms < 100; ms += 10) g.update(false, ms);
    g.update(true, 100);
    g.update(true, 120);                                         // 20 ms glitch < 30 ms debounce
    for (uint32_t ms = 125; ms < 300; ms += 10) g.update(false, ms);
    check(g.mode() == Mode::Off, "a 20 ms noise spike does not change mode");
  }

  std::printf("\n%s (%d failed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
  return fails ? 1 : 0;
}
