// sim.cpp -- runs the REAL firmware control code (../ebike_firmware/control.cpp)
// against a simulated motor + speed controller + bike, on your laptop.
//
// Build and run:
//   g++ -O2 -std=c++17 -I../ebike_firmware sim.cpp ../ebike_firmware/control.cpp -o sim
//   ./sim stand > stand.csv      (bike on the stand, current steps + load step + brake)
//   ./sim road  > road.csv       (riding, static vs dynamic assist over a hill)
//   python3 plot.py stand.csv    (or road.csv)
//
// Every plant number below is a GUESS for a 24 V 775 motor. Replace them with
// your bench measurements (R, Ke, controller lag, dead band) when you have them.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include "control.h"

struct Plant {
  // Motor (775, ~20,000 rpm no-load at 24 V)
  float R = 0.4f;          // ohm, winding resistance       -> measure with multimeter
  float L = 0.5e-3f;       // H, winding inductance
  float Ke = 0.0116f;      // V/(rad/s) = Kt in N*m/A       -> HUSETOO datasheet 11.598 mNm/A
  // Speed controller
  float tauCtrl = 0.005f;  // s, MOSFET module: motor L/R + INA260 averaging (was 0.05 with the 555 controller)
  float deadband = 0.0f;   // MOSFET module has no dead band (was 0.10 with the 555 controller)
  // Drive
  float N = 5.0f;          // motor-to-roller reduction
  float rr = 0.022f;       // m, roller radius
  // Bike
  float m = 90.0f;         // kg (use ~4 kg equivalent for the wheel on a stand)
  float b = 3.3f;          // N/(m/s), linearized drag  -> coast-down test
  float Vb = 27.3f;        // V, battery (measured, 7S)

  // State
  float duty = 0, i = 0, v = 0;

  void step(float throttle, float Frider, float grade, float Fload, float dt) {
    float cmd = throttle < deadband ? 0.0f : (throttle - deadband) / (1.0f - deadband);
    duty += (cmd - duty) / tauCtrl * dt;
    float omega = N * v / rr;
    float di = (duty * Vb - R * i - Ke * omega) / L;
    i += di * dt;
    if (i < 0) i = 0;                       // one-quadrant controller, no regen
    float Fm = Ke * i * N / rr;
    float a = (Frider + Fm - b * v - Fload - m * 9.81f * grade) / m;
    v += a * dt;
    if (v < 0) v = 0;
  }
  float batteryCurrent() const { return duty * i; }  // what the INA260 sees
};

int main(int argc, char** argv) {
  bool road = argc > 1 && std::strcmp(argv[1], "road") == 0;
  Plant pl;
  if (!road) { pl.m = 4.0f; pl.b = 8.0f; }   // rear wheel on a stand with trainer resistance

  CurrentLoop loop;
  AssistLaw assist;
  EnergyMeter meter;
  std::mt19937 rng(1);
  std::normal_distribution<float> noise(0.0f, 0.03f);   // INA260-ish noise, A

  const float dtPlant = 1e-5f, dtCtrl = 0.01f;           // plant 100 kHz, control 100 Hz
  const float T = road ? 60.0f : 10.0f;
  float iRef = 0, throttle = 0, iMeas = 0;
  int ctrlEvery = (int)std::lround(dtCtrl / dtPlant);
  if (road) pl.v = 4.0f;

  std::printf("t,i_ref,i_batt,i_motor,throttle,speed_kmh,grade_pct,wh,mode\n");
  long nSteps = (long)(T / dtPlant);
  for (long k = 0; k < nSteps; ++k) {
    float t = k * dtPlant;

    // Scenario inputs
    float Frider = 0, grade = 0, Fload = 0;
    bool brake = false;
    Mode mode = Mode::Dynamic;
    if (!road) {
      iRef = t < 0.5f ? 0 : t < 3.0f ? 3.0f : t < 5.5f ? 6.0f : 3.0f;   // current steps
      if (t > 7.0f && t < 8.5f) Fload = 15.0f;                          // brake-drag load step
      if (t > 9.3f) brake = true;                                        // brake lever
    } else {
      mode = t < 30.0f ? Mode::Static : Mode::Dynamic;                   // first half static
      float tt = std::fmod(t, 30.0f);
      grade = (tt > 10.0f && tt < 22.0f) ? 0.06f : 0.0f;                 // 6% hill
      Frider = 15.0f + (grade > 0 ? 15.0f : 0.0f);                       // rider pushes harder uphill
    }

    if (k % ctrlEvery == 0) {
      iMeas = pl.batteryCurrent() + noise(rng);
      if (road) {
        AssistInputs in;
        float crankTorque = Frider * 0.34f / 2.0f;                       // rough wheel->crank conversion
        in.torqueNm = crankTorque;
        in.gradePct = grade * 100.0f;
        in.speedKmh = pl.v * 3.6f;
        in.pedaling = true;
        in.brake = false;
        in.torqueFresh = true;
        iRef = assist.update(mode, in, dtCtrl);
      }
      throttle = loop.update(iRef, iMeas, pl.Vb, !brake, dtCtrl);
      meter.add(pl.Vb, pl.batteryCurrent(), pl.v, dtCtrl);
      if (k % (ctrlEvery * 2) == 0)
        std::printf("%.3f,%.3f,%.3f,%.3f,%.4f,%.3f,%.1f,%.4f,%d\n", t, iRef, iMeas, pl.i, throttle,
                    pl.v * 3.6f, grade * 100.0f, meter.wh(), (int)mode);
    }
    pl.step(throttle, Frider, grade, Fload, dtPlant);
  }
  std::fprintf(stderr, "Energy used: %.3f Wh over %.3f km\n", meter.wh(), meter.km());
  return 0;
}
