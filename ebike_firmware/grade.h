// grade.h -- road grade estimate (Caitlyn's method, ported from estimate_grade.py).
// Pure C++ (no Arduino code), so it is tested on the laptop: pc_sim/test_grade.cpp
//
// Caitlyn's method:   fused = alpha * baro_grade + (1 - alpha) * imu_grade,  alpha = 0.7
//   baro_grade = 100 * (change in barometer altitude) / (distance travelled)
//   imu_grade  = 100 * tan(pitch),  pitch = atan2(ax, sqrt(ay^2 + az^2))
//
// Two changes for running at 10 Hz on the bike (her Python used samples ~15 m apart):
//   1. baro_grade is taken over the last WINDOW metres of travel (default 15 m),
//      not between consecutive samples -- over 0.5 m the barometer's +-0.1-0.2 m
//      jitter would read as +-30 % grade.
//   2. The IMU is zeroed on level ground (the board is never mounted perfectly flat):
//      the first `levelSamples` readings after power-up are averaged as the offset.
//      Power up with the bike standing on level ground, or re-level with the 'l' command.
// Also: the IMU pitch is low-pass filtered (pedalling/road vibration), and the output
// is clamped to +-maxGradePct. Before the bike has moved one window, only the IMU is used.
//
// Known limitation (same as her Python): accelerometer pitch reads speeding up as
// uphill and braking as downhill (~10 % grade per 1 m/s^2). Brake already cuts assist.
#pragma once
#include <math.h>
#include <stdint.h>

struct GradeParams {
  float alpha = 0.7f;          // weight on the barometer (Caitlyn: sweep_alpha.py)
  float windowM = 15.0f;       // barometer grade measured over this much travel
  float pointSpacingM = 1.0f;  // store an altitude point every metre
  float altTauS = 0.5f;        // barometer altitude smoothing
  float pitchTauS = 0.5f;      // IMU pitch smoothing
  float maxGradePct = 25.0f;   // clamp
  float pitchSign = 1.0f;      // -1 if the IMU's X arrow points BACKWARD on the bike
  int levelSamples = 20;       // samples averaged at power-up for the level offset (2 s at 10 Hz)
  bool useImu = true;          // false = barometer only (trail demo with a hand-carried board)
};

class GradeEstimator {
 public:
  explicit GradeEstimator(const GradeParams& p = GradeParams()) : p_(p) {}
  GradeParams& params() { return p_; }

  // Call at ~10 Hz. altM = barometer altitude (m), a* = accelerometer (any units, e.g. g),
  // distM = distance travelled (m, from the wheel sensor). Pass NAN for a failed read.
  // Returns grade in %, uphill positive.
  float update(float altM, float ax, float ay, float az, float distM, float dt) {
    if (!p_.useImu) { imuValid_ = false; ax = NAN; }
    // ---- IMU: pitch -> grade ----
    if (!isnan(ax) && !isnan(ay) && !isnan(az)) {
      float raw = p_.pitchSign * atan2f(ax, sqrtf(ay * ay + az * az)) * 57.29578f;  // deg
      if (levelCount_ < p_.levelSamples) {           // still collecting the level offset
        levelSum_ += raw;
        if (++levelCount_ == p_.levelSamples) levelOffsetDeg_ = levelSum_ / p_.levelSamples;
      }
      float a = dt / (p_.pitchTauS + dt);
      pitchDeg_ = imuValid_ ? pitchDeg_ + a * (raw - pitchDeg_) : raw;
      imuValid_ = true;
    }
    bool leveled = levelCount_ >= p_.levelSamples;
    imuGradePct_ = (imuValid_ && leveled) ? 100.0f * tanf((pitchDeg_ - levelOffsetDeg_) / 57.29578f) : 0.0f;

    // ---- Barometer: altitude change over the last windowM of travel ----
    if (!isnan(altM)) {
      float a = dt / (p_.altTauS + dt);
      altM_ = altValid_ ? altM_ + a * (altM - altM_) : altM;
      altValid_ = true;
      if (n_ > 0 && distM < pts_[newest()].d - 0.5f) { n_ = 0; head_ = 0; baroValid_ = false; }  // distance was reset ('z')
      // Every metre of travel: store a point and recompute the barometer grade from the
      // newest stored point that is at least windowM behind us.
      if (n_ == 0 || distM - pts_[newest()].d >= p_.pointSpacingM) {
        push(distM, altM_);
        for (int k = 1; k < n_; k++) {
          const Pt& q = pts_[(head_ - 1 - k + N) % N];
          float dd = distM - q.d;
          if (dd >= p_.windowM) {
            baroGradePct_ = 100.0f * (altM_ - q.alt) / dd;
            baroValid_ = true;
            break;
          }
        }
      }
      // (when stopped, no new points are stored, so the last baro grade is held)
    }

    // ---- Fuse (Caitlyn's weights) ----
    float g;
    if (baroValid_ && imuValid_ && leveled) g = p_.alpha * baroGradePct_ + (1.0f - p_.alpha) * imuGradePct_;
    else if (imuValid_ && leveled) g = imuGradePct_;
    else if (baroValid_) g = baroGradePct_;
    else g = 0.0f;
    if (g > p_.maxGradePct) g = p_.maxGradePct;
    if (g < -p_.maxGradePct) g = -p_.maxGradePct;
    gradePct_ = g;
    return g;
  }

  // Re-zero the IMU (bike standing on level ground): averages the next levelSamples readings.
  void relevel() { levelCount_ = 0; levelSum_ = 0; }

  float gradePct() const { return gradePct_; }
  float baroGradePct() const { return baroValid_ ? baroGradePct_ : NAN; }
  float imuGradePct() const { return imuGradePct_; }
  float altitudeM() const { return altM_; }
  float levelOffsetDeg() const { return levelOffsetDeg_; }
  bool leveled() const { return levelCount_ >= p_.levelSamples; }

 private:
  struct Pt { float d, alt; };
  static const int N = 64;     // >= windowM / pointSpacingM + a few
  int newest() const { return (head_ - 1 + N) % N; }
  void push(float d, float alt) {
    pts_[head_] = {d, alt};
    head_ = (head_ + 1) % N;
    if (n_ < N) n_++;
  }

  GradeParams p_;
  Pt pts_[N];
  int head_ = 0, n_ = 0;
  float altM_ = 0, pitchDeg_ = 0;
  bool altValid_ = false, imuValid_ = false, baroValid_ = false;
  float baroGradePct_ = 0, imuGradePct_ = 0, gradePct_ = 0;
  int levelCount_ = 0;
  float levelSum_ = 0, levelOffsetDeg_ = 0;
};
