// test_grade.cpp -- checks the grade estimator (ebike_firmware/grade.h) on the laptop,
// including against Caitlyn's Python results on her Danehy trail profile.
//   g++ -std=c++17 -I../ebike_firmware test_grade.cpp -o test_grade && ./test_grade
// Reads data/danehy_synthetic.csv (her input) and data/danehy_estimated.csv (her output
// from estimate_grade.py). Writes grade_compare.csv for plotting.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#include "grade.h"

static int fails = 0;
static void check(bool ok, const char* what) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) fails++;
}

struct Row { double t, d, elev, baro, pitch, fused; };

static std::vector<std::vector<double>> readCsv(const char* path) {
  std::vector<std::vector<double>> out;
  std::ifstream f(path);
  std::string line;
  std::getline(f, line);  // header
  while (std::getline(f, line)) {
    std::vector<double> v; std::stringstream ss(line); std::string c;
    while (std::getline(ss, c, ',')) v.push_back(std::stod(c));
    if (!v.empty()) out.push_back(v);
  }
  return out;
}

// Feed the trail profile at 10 Hz (linear interpolation between her 10 s rows).
// baroNoiseM > 0 adds random barometer jitter. Returns grade at each of her rows,
// and (optionally) the per-sample method's grade (her Python run at 10 Hz).
static void runTrail(const std::vector<Row>& R, double baroNoiseM, std::vector<double>& mine,
                     std::vector<double>* perSample, double* rmsMine, double* rmsPer) {
  GradeParams p; p.levelSamples = 0;          // her data starts on a slope; no auto-level here
  GradeEstimator g(p);
  std::mt19937 rng(155); std::normal_distribution<double> n(0.0, baroNoiseM > 0 ? baroNoiseM : 1e-9);
  const double dt = 0.1;
  double prevAlt = NAN, prevD = 0, se1 = 0, se2 = 0; int cnt = 0;
  mine.assign(R.size(), 0); if (perSample) perSample->assign(R.size(), 0);
  for (size_t i = 1; i < R.size(); i++) {
    double trueG = 100.0 * (R[i].elev - R[i - 1].elev) / (R[i].d - R[i - 1].d);
    int steps = (int)std::lround((R[i].t - R[i - 1].t) / dt);
    for (int k = 1; k <= steps; k++) {
      double u = (double)k / steps;
      double d = R[i - 1].d + u * (R[i].d - R[i - 1].d);
      double alt = R[i - 1].baro + u * (R[i].baro - R[i - 1].baro) + (baroNoiseM > 0 ? n(rng) : 0);
      double pit = (R[i - 1].pitch + u * (R[i].pitch - R[i - 1].pitch)) / 57.29578;
      float out = g.update((float)alt, (float)std::sin(pit), 0.0f, (float)std::cos(pit), (float)d, (float)dt);
      // Caitlyn's Python method applied sample-to-sample at 10 Hz
      double imu = 100.0 * std::tan(pit), per = imu;
      if (!std::isnan(prevAlt) && d - prevD > 1e-6) per = 0.7 * 100.0 * (alt - prevAlt) / (d - prevD) + 0.3 * imu;
      prevAlt = alt; prevD = d;
      if (R[i].t >= 30) { se1 += (out - trueG) * (out - trueG); se2 += (per - trueG) * (per - trueG); cnt++; }
      if (k == steps) { mine[i] = out; if (perSample) (*perSample)[i] = per; }
    }
  }
  if (rmsMine) *rmsMine = std::sqrt(se1 / cnt);
  if (rmsPer) *rmsPer = std::sqrt(se2 / cnt);
}

int main() {
  // ---------------- Caitlyn's trail profile ----------------
  auto in = readCsv("data/danehy_synthetic.csv");    // t, d, elev_true, baro_alt, pitch, speed
  auto est = readCsv("data/danehy_estimated.csv");   // ..., baro_g, imu_g, fused_g (col 8)
  if (in.size() < 3 || est.size() != in.size()) {
    std::printf("FAIL  could not read data/danehy_*.csv\n");
    return 1;
  }
  std::vector<Row> R;
  for (size_t i = 0; i < in.size(); i++) R.push_back({in[i][0], in[i][1], in[i][2], in[i][3], in[i][4], est[i][8]});

  std::vector<double> mine;
  runTrail(R, 0.0, mine, nullptr, nullptr, nullptr);
  std::ofstream csv("grade_compare.csv");
  csv << "time_s,true_grade_pct,caitlyn_python_pct,firmware_pct\n";
  std::printf("\n time   true   Caitlyn(Python)   firmware(C++)\n");
  double eP = 0, eF = 0, diff = 0; int n = 0;
  for (size_t i = 1; i < R.size(); i++) {
    double trueG = 100.0 * (R[i].elev - R[i - 1].elev) / (R[i].d - R[i - 1].d);
    std::printf("%5.0f  %6.2f     %6.2f          %6.2f\n", R[i].t, trueG, R[i].fused, mine[i]);
    csv << R[i].t << "," << trueG << "," << R[i].fused << "," << mine[i] << "\n";
    if (R[i].t >= 30) {   // after the first 15 m window has filled
      eP += std::fabs(R[i].fused - trueG); eF += std::fabs(mine[i] - trueG);
      diff += std::fabs(mine[i] - R[i].fused); n++;
    }
  }
  std::printf("\nmean |error| vs true (t >= 30 s):  Caitlyn %.2f %%   firmware %.2f %%   (mean |firmware - Caitlyn| %.2f %%)\n\n",
              eP / n, eF / n, diff / n);
  check(eF / n < eP / n + 0.5, "firmware port is as accurate as Caitlyn's Python on her trail data");
  check(diff / n < 1.5, "firmware port agrees with Caitlyn's Python within 1.5 % grade on average");

  // Realistic barometer jitter (+-0.15 m) at 10 Hz: why the 15 m window is needed
  double rmsMine, rmsPer;
  runTrail(R, 0.15, mine, nullptr, &rmsMine, &rmsPer);
  std::printf("with 0.15 m barometer noise at 10 Hz: RMS error  15 m window %.1f %%   sample-to-sample %.1f %%\n",
              rmsMine, rmsPer);
  check(rmsMine < 3.0, "15 m window keeps barometer noise small (< 3 % RMS)");
  check(rmsPer > 3 * rmsMine, "sample-to-sample method is much noisier (motivates the window)");

  // ---------------- Basic behaviour ----------------
  {  // IMU mounted 3 deg nose-up on a flat road: leveling removes it
    GradeEstimator g;   // levelSamples = 20
    float s = std::sin(3.0f / 57.29578f), c = std::cos(3.0f / 57.29578f), out = 0;
    for (int k = 0; k < 300; k++) out = g.update(10.0f, s, 0, c, k * 0.5f, 0.1f);
    check(g.leveled() && std::fabs(out) < 0.3f, "3 deg mounting tilt is zeroed on level ground");
  }
  {  // steady 5 % hill, bike moving 5 m/s
    GradeParams p; p.levelSamples = 0; GradeEstimator g(p);
    float th = std::atan(0.05f), out = 0;
    for (int k = 0; k < 600; k++) { float d = k * 0.5f; out = g.update(0.05f * d, std::sin(th), 0, std::cos(th), d, 0.1f); }
    check(std::fabs(out - 5.0f) < 0.3f, "steady 5 % hill reads 5 %");
    // stop on the hill: distance stops growing -> estimate holds, stays finite
    float held = out;
    for (int k = 0; k < 100; k++) out = g.update(15.0f, std::sin(th), 0, std::cos(th), 300.0f, 0.1f);
    check(std::isfinite(out) && std::fabs(out - held) < 0.5f, "stopped on a hill: grade holds");
    // 'z' resets distance to 0 -> no garbage
    for (int k = 0; k < 50; k++) out = g.update(15.0f, 0, 0, 1, k * 0.5f, 0.1f);
    check(std::isfinite(out) && std::fabs(out) < 6.0f, "distance reset does not produce garbage");
  }
  {  // no sensors at all -> 0 (assist law then simply has no grade term)
    GradeEstimator g; float out = 1;
    for (int k = 0; k < 50; k++) out = g.update(NAN, NAN, NAN, NAN, k * 0.5f, 0.1f);
    check(out == 0.0f, "both sensors missing -> grade 0");
  }
  {  // barometer missing -> IMU only
    GradeParams p; p.levelSamples = 0; GradeEstimator g(p);
    float th = std::atan(0.08f), out = 0;
    for (int k = 0; k < 100; k++) out = g.update(NAN, std::sin(th), 0, std::cos(th), k * 0.5f, 0.1f);
    check(std::fabs(out - 8.0f) < 0.3f, "barometer missing -> IMU-only grade");
  }
  {  // trail demo: barometer only, walking 4 km/h, board tilted randomly by hand
    GradeParams p; p.useImu = false; GradeEstimator g(p);
    float v = 4.0f / 3.6f, d = 0, out = 0, onFlat = 0;
    for (int k = 0; k < 1200; k++) {           // 60 s flat, then 60 s of 10 % climb
      d += v * 0.1f;
      float alt = d < 66.7f ? 5.0f : 5.0f + 0.10f * (d - 66.7f);
      out = g.update(alt, 0.3f, 0.1f, 0.9f, d, 0.1f);   // tilted IMU must be ignored
      if (k == 550) onFlat = out;
    }
    check(std::fabs(onFlat) < 0.3f && std::fabs(out - 10.0f) < 0.5f, "trail demo: barometer-only grade, IMU tilt ignored");
  }
  {  // absurd tilt is clamped
    GradeParams p; p.levelSamples = 0; GradeEstimator g(p);
    float out = 0;
    for (int k = 0; k < 100; k++) out = g.update(NAN, std::sin(0.7f), 0, std::cos(0.7f), k * 0.5f, 0.1f);
    check(out == 25.0f, "grade clamped to +-25 %");
  }

  std::printf("\n%s (%d failed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
  return fails ? 1 : 0;
}
