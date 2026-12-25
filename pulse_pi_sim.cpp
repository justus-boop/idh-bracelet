// PC simulations of the IDH bracelet firmware: PI accuracy and pulse-size L3, through the real sensors.h + logic.h code.
// Build from the firmware package folder (needs host_tests/Arduino.h):
//   g++ -std=c++17 -O2 -w -DHOST_TEST -I host_tests -I idh_bracelet pulse_pi_sim.cpp -o sim
//   ./sim a   PI accuracy     ./sim b   pulse-size L3 scenarios     ./sim c   extra checks
#include "logic.h"
#include "sensors.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <random>
#include <vector>
#include <functional>
unsigned long g_ms = 0; bool g_demoMode = false;

// One heartbeat shape, 0..1 peak-to-trough (systolic wave + diastolic wave), phase p in [0,1)
static double shape(double p) {
  double s = exp(-pow((p - 0.18) / 0.075, 2)) + 0.38 * exp(-pow((p - 0.47) / 0.11, 2));
  return s / 1.0;   // max ~1.0 at p=0.18
}
struct Gen {
  double dc = 70000, pi = 1.0, hr = 72, breathMod = 0.10, breathHz = 0.25, wander = 0.002, noise = 30, hrv = 0.03;
  std::function<double(double)> piAt;      // optional PI(t) in % (overrides pi)
  std::function<double(double)> hrAt;
  std::function<double(double)> dcAt;
  std::mt19937 rng{1}; std::normal_distribution<double> nz{0, 1};
  double ph = 0;
  double lastTruePI = 0;
  long sample(double t) {
    double h = hrAt ? hrAt(t) : hr;
    h *= 1 + hrv * sin(2 * M_PI * breathHz * t);                  // respiratory sinus arrhythmia
    ph += h / 60.0 * 0.01;
    double p = fmod(ph, 1.0);
    double d = dcAt ? dcAt(t) : dc;
    double piNow = piAt ? piAt(t) : pi;
    lastTruePI = piNow;
    double ac = piNow / 100.0 * d * (1 + breathMod * sin(2 * M_PI * breathHz * t));
    double base = d * (1 + wander * sin(2 * M_PI * breathHz * t + 1.0));
    return (long)(base - ac * shape(p) / 1.0 + noise * nz(rng));
  }
};
static double shapePeakToTrough() { double mx = -1, mn = 9; for (int i = 0; i < 1000; i++) { double v = shape(i / 1000.0); mx = fmax(mx, v); mn = fmin(mn, v); } return mx - mn; }

// ---------------------------------------------------------------- A. PI accuracy
static void simPI() {
  printf("\n=== A. PI accuracy: device PI vs true PI (true = raw peak-to-trough AC / DC x 100), DC 70000 ===\n");
  double p2t = shapePeakToTrough();
  printf("true PI\\HR      50 bpm            75 bpm            110 bpm      (device/true ratio, mean over 60-180 s; noise 30 counts, breathing 10%%)\n");
  for (double pi : {0.1, 0.2, 0.5, 1.0, 2.0, 5.0}) {
    printf("%5.1f %%  ", pi);
    for (double hr : {50.0, 75.0, 110.0}) {
      Gen g; g.pi = pi / p2t; g.hr = hr; g.rng.seed(3);
      PPGFinger f; f.setImuActive(true);
      double sum = 0; int n = 0;
      for (long k = 0; k < 18000; k++) {
        double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
        long ir = g.sample(t), red = ir;
        f.ingestSamples(&red, &ir, 1, now);
        PPGFinger::RbvPair q; while (f.takeRBVSample(q)) {} unsigned long bt; float ba; while (f.takeBeatAC(bt, ba)) {}
        if (t >= 60 && k % 100 == 0 && f.validBeats() > 0) { sum += f.currentPI(); n++; }
      }
      double dev = n ? sum / n : 0;
      printf("  %6.3f (x%.2f)   ", dev, dev / pi);
    }
    printf("\n");
  }
  // noise and breathing sensitivity at PI 1 %, 75 bpm
  printf("\nPI 1.0 %%, 75 bpm, varying noise (counts SD) and breathing modulation:\n");
  for (double nzv : {0.0, 30.0, 100.0, 300.0}) for (double bm : {0.0, 0.10, 0.30}) {
    Gen g; g.pi = 1.0 / p2t; g.noise = nzv; g.breathMod = bm; g.rng.seed(5);
    PPGFinger f; f.setImuActive(true); double sum = 0, sq = 0; int n = 0;
    for (long k = 0; k < 18000; k++) {
      double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
      long ir = g.sample(t), red = ir; f.ingestSamples(&red, &ir, 1, now);
      PPGFinger::RbvPair q; while (f.takeRBVSample(q)) {} unsigned long bt; float ba; while (f.takeBeatAC(bt, ba)) {}
      if (t >= 60 && k % 100 == 0 && f.validBeats() > 0) { double v = f.currentPI(); sum += v; sq += v * v; n++; }
    }
    double m = n ? sum / n : 0, sd = n > 1 ? sqrt(fmax(0, sq / n - m * m)) : 0;
    printf("  noise %5.0f  breathing %3.0f%%  ->  PI %.3f +/- %.3f (beats %lu)\n", nzv, bm * 100, m, sd, f.beatCount());
  }
}

// ---------------------------------------------------------------- B/C. pulse size L3 end to end
struct SessResult { double l3OnMin = -1, l3OffMin = -1; double minM = 9, maxM = -9; int onEvents = 0; double ref = 0; double crossMin = -1; };
// Runs a session: 3 min before T0 (finger on), then `mins` minutes of Stage 2.
static SessResult session(Gen &g, double mins, bool highRisk = false, std::function<void(double, PPGFinger &)> imu = nullptr, bool verbose = false) {
  PPGFinger f; f.setImuActive(true); PulseSizeTracker ps; SessResult r;
  const double pre = 180; bool started = false; double t0 = pre;
  long total = (long)((pre + mins * 60) * 100);
  bool wasOn = false;
  for (long k = 0; k < total; k++) {
    double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
    if (imu) imu(t - t0, f);
    long ir = g.sample(t), red = ir;
    f.ingestSamples(&red, &ir, 1, now);
    PPGFinger::RbvPair q; while (f.takeRBVSample(q)) {}
    if (!started && t >= pre) { ps.start(now); started = true; }
    unsigned long bt; float ba; while (f.takeBeatAC(bt, ba)) if (started) ps.addBeat(bt, ba);
    if (started && k % 100 == 0) {
      ps.tick(now, highRisk);
      double tm = (t - t0) / 60.0;
      if (ps.refSet && r.ref == 0) r.ref = ps.ref;
      if (ps.mOk) { r.minM = fmin(r.minM, ps.m); r.maxM = fmax(r.maxM, ps.m); }
      if (ps.on && !wasOn) { r.onEvents++; if (r.l3OnMin < 0) r.l3OnMin = tm; }
      if (!ps.on && wasOn && r.l3OffMin < 0) r.l3OffMin = tm;
      wasOn = ps.on;
      if (verbose && k % 6000 == 0) printf("    t=T0%+5.1f min  m=%s%.2f  L3=%d  PI=%.2f\n", tm, ps.mOk ? "" : "(invalid)", ps.m, ps.on, f.currentPI());
    }
  }
  return r;
}
static const char *fmtMin(double v, char *b) { if (v < 0) snprintf(b, 16, "never"); else snprintf(b, 16, "%.1f min", v); return b; }

static void simL3() {
  printf("\n=== B. Pulse size L3 through the full pipeline (raw IR -> beat detector -> AC per beat -> tracker) ===\n");
  printf("Session = 3 min before T0, then Stage 2. PI 1 %% at T0, 72 bpm, noise 30, breathing 10 %%, IMU present.\n");
  char b1[16], b2[16];
  struct Sc { const char *name; std::function<void(Gen &)> setup; double mins; double crossMin; };
  // pulse size factor helpers (relative to T0)
  auto ramp = [](double t, double t0s, double t1s, double a, double b) { double tt = t - 180; if (tt < t0s) return a; if (tt > t1s) return b; return a + (b - a) * (tt - t0s) / (t1s - t0s); };
  std::vector<Sc> sc = {
    {"stable 4 h", [](Gen &g) { g.pi = 1.0 / shapePeakToTrough(); }, 240, -1},
    {"stable 4 h, breathing 30 %", [](Gen &g) { g.pi = 1.0 / shapePeakToTrough(); g.breathMod = 0.30; }, 240, -1},
    {"stable 4 h, noise 150, PI 0.3 %", [](Gen &g) { g.pi = 0.3 / shapePeakToTrough(); g.noise = 150; }, 240, -1},
    {"pulse falls 100->40 % over T0+10..40 min", [ramp](Gen &g) { double p0 = 1.0 / shapePeakToTrough(); g.piAt = [=](double t) { return p0 * ramp(t, 600, 2400, 1.0, 0.4); }; }, 60, 10 + 30 * (0.4 / 0.6)},
    {"pulse falls 100->70 % over T0+10..40 min", [ramp](Gen &g) { double p0 = 1.0 / shapePeakToTrough(); g.piAt = [=](double t) { return p0 * ramp(t, 600, 2400, 1.0, 0.7); }; }, 90, -1},
    {"sudden drop to 50 % at T0+15 min", [](Gen &g) { double p0 = 1.0 / shapePeakToTrough(); g.piAt = [=](double t) { return t - 180 < 900 ? p0 : p0 * 0.5; }; }, 40, 15},
    {"drop to 50 % at T0+15, recovers at T0+30", [](Gen &g) { double p0 = 1.0 / shapePeakToTrough(); g.piAt = [=](double t) { double tt = t - 180; return (tt >= 900 && tt < 1800) ? p0 * 0.5 : p0; }; }, 60, 15},
    {"HR 72->110 bpm over T0+10..40 (pulse size constant)", [ramp](Gen &g) { g.pi = 1.0 / shapePeakToTrough(); g.hrAt = [ramp](double t) { return ramp(t, 600, 2400, 72, 110); }; }, 60, -1},
    {"finger re-seated at T0+15: DC +10 %, pulse -35 %", [](Gen &g) { double p0 = 1.0 / shapePeakToTrough(); g.piAt = [=](double t) { return t - 180 < 900 ? p0 : p0 * 0.65 / 1.10; }; g.dcAt = [](double t) { return t - 180 < 900 ? 70000.0 : 77000.0; }; }, 40, -1},
    {"finger re-seated at T0+15: DC +10 %, pulse -20 %", [](Gen &g) { double p0 = 1.0 / shapePeakToTrough(); g.piAt = [=](double t) { return t - 180 < 900 ? p0 : p0 * 0.80 / 1.10; }; g.dcAt = [](double t) { return t - 180 < 900 ? 70000.0 : 77000.0; }; }, 40, -1},
  };
  printf("%-50s %8s %10s %10s %12s %12s\n", "scenario", "ref AC", "m min", "m max", "L3 on", "L3 off");
  for (auto &s : sc) {
    Gen g; g.rng.seed(11); s.setup(g);
    SessResult r = session(g, s.mins);
    printf("%-50s %8.1f %10.2f %10.2f %12s %12s", s.name, r.ref, r.minM, r.maxM, fmtMin(r.l3OnMin, b1), fmtMin(r.l3OffMin, b2));
    if (s.crossMin > 0) printf("   (true ratio crosses 0.60 at T0+%.1f min)", s.crossMin);
    printf("\n");
  }
  // L1 threshold 0.65 on a decline to 62 %
  { Gen g; g.rng.seed(12); double p0 = 1.0 / shapePeakToTrough(); g.piAt = [=](double t) { return t - 180 < 900 ? p0 : p0 * 0.62; };
    SessResult a = session(g, 40, false); Gen g2; g2.rng.seed(12); g2.piAt = g.piAt; SessResult bb = session(g2, 40, true);
    printf("%-50s %8s %10.2f %10.2f %12s %12s\n", "drop to 62 % at T0+15, no L1 (threshold 0.60)", "", a.minM, a.maxM, fmtMin(a.l3OnMin, b1), "");
    printf("%-50s %8s %10.2f %10.2f %12s %12s\n", "drop to 62 % at T0+15, L1 set (threshold 0.65)", "", bb.minM, bb.maxM, fmtMin(bb.l3OnMin, b1), ""); }
  // movement: hand moves 20 s every 3 min, with a light artefact; IMU blanks it
  { Gen g; g.rng.seed(13); g.pi = 1.0 / shapePeakToTrough();
    std::mt19937 mr(9); std::uniform_real_distribution<double> u(-1, 1);
    Gen *gp = &g; auto base = g.dcAt;
    g.dcAt = [=](double t) mutable { double tt = t - 180; double inMove = fmod(tt + 1000, 180) < 20; return 70000.0 * (1 + (inMove ? 0.05 * sin(2 * M_PI * 1.5 * t) : 0)); };
    auto imu = [](double tt, PPGFinger &f) { if (fmod(tt + 1000, 180) < 20) f.setExternalMotionUntil(g_ms + IMU_HOLD_MS); };
    SessResult r = session(g, 120, false, imu); (void)gp; (void)base;
    printf("%-50s %8.1f %10.2f %10.2f %12s %12s\n", "stable 2 h, hand moves 20 s every 3 min (IMU)", r.ref, r.minM, r.maxM, fmtMin(r.l3OnMin, b1), fmtMin(r.l3OffMin, b2)); }
  // false alarm rate over many seeds, stable 4 h with realistic slow drift of pulse size (+/-15 %, 20 min period)
  { int fa = 0; double worst = 9;
    for (int s = 0; s < 20; s++) { Gen g; g.rng.seed(100 + s); double p0 = 1.0 / shapePeakToTrough();
      g.piAt = [=](double t) { return p0 * (1 + 0.15 * sin(2 * M_PI * t / 1200 + s)); };
      SessResult r = session(g, 240); if (r.l3OnMin >= 0) fa++; worst = fmin(worst, r.minM); }
    printf("\n20 stable 4 h sessions with slow +/-15 %% pulse drift: L3 fired in %d, lowest m %.2f\n", fa, worst); }
  { int fa = 0; double worst = 9;
    for (int s = 0; s < 20; s++) { Gen g; g.rng.seed(200 + s); double p0 = 1.0 / shapePeakToTrough();
      g.piAt = [=](double t) { return p0 * (1 + 0.30 * sin(2 * M_PI * t / 1200 + s)); };
      SessResult r = session(g, 240); if (r.l3OnMin >= 0) fa++; worst = fmin(worst, r.minM); }
    printf("20 stable 4 h sessions with slow +/-30 %% pulse drift: L3 fired in %d, lowest m %.2f\n", fa, worst); }
}

static void simExtra() {
  printf("\n=== C. Extra checks ===\n");
  char b1[16];
  printf("Finger re-seated at T0+15 min (DC +10 %%), pulse size step after re-seat:\n");
  for (double drop : {0.30, 0.35, 0.38, 0.40, 0.45, 0.50}) for (int l1 = 0; l1 < 2; l1++) {
    Gen g; g.rng.seed(21); double p0 = 1.0 / shapePeakToTrough();
    g.piAt = [=](double t) { return t - 180 < 900 ? p0 : p0 * (1 - drop) / 1.10; };
    g.dcAt = [](double t) { return t - 180 < 900 ? 70000.0 : 77000.0; };
    SessResult r = session(g, 40, l1);
    printf("  pulse -%2.0f %%  L1=%d  ->  m min %.2f, L3 %s\n", drop * 100, l1, r.minM, fmtMin(r.l3OnMin, b1));
  }
  printf("Reference phase: slow +/-30 %% pulse swing (20 min period), reference taken at different points of the swing:\n");
  for (double phase : {0.0, 0.25, 0.5, 0.75}) {
    Gen g; g.rng.seed(31); double p0 = 1.0 / shapePeakToTrough();
    g.piAt = [=](double t) { return p0 * (1 + 0.30 * sin(2 * M_PI * ((t - 180) / 1200 + phase))); };
    SessResult r = session(g, 120);
    double atRef = 1 + 0.30 * sin(2 * M_PI * (150.0 / 1200 + phase));
    printf("  pulse at T0+2.5 min = %.2f x average  ->  m min %.2f, L3 %s\n", atRef, r.minM, fmtMin(r.l3OnMin, b1));
  }
  printf("HR rise with a real pulse fall (100->40 %% over T0+10..40, HR 72->110 over the same time):\n");
  { Gen g; g.rng.seed(41); double p0 = 1.0 / shapePeakToTrough();
    auto ramp = [](double t, double a, double b) { double tt = t - 180; if (tt < 600) return a; if (tt > 2400) return b; return a + (b - a) * (tt - 600) / 1800; };
    g.piAt = [=](double t) { return p0 * ramp(t, 1.0, 0.4); }; g.hrAt = [=](double t) { return ramp(t, 72, 110); };
    SessResult r = session(g, 60);
    printf("  L3 %s (true ratio crosses 0.60 at T0+30.0 min; pulse fall alone gave 32.7 min)\n", fmtMin(r.l3OnMin, b1)); }
  printf("Pulse-size test command q (new beats x0.5) at T0+15 min, through the full pipeline:\n");
  { Gen g; g.rng.seed(51); g.pi = 1.0 / shapePeakToTrough();
    PPGFinger f; f.setImuActive(true); PulseSizeTracker ps; double on = -1;
    for (long k = 0; k < (long)((180 + 40 * 60) * 100); k++) { double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
      long ir = g.sample(t), red = ir; f.ingestSamples(&red, &ir, 1, now); PPGFinger::RbvPair q; while (f.takeRBVSample(q)) {}
      if (k == 18000) ps.start(now); if (k == 18000 + 90000) ps.sim = 0.5f;
      unsigned long bt; float ba; while (f.takeBeatAC(bt, ba)) if (k >= 18000) ps.addBeat(bt, ba);
      if (k >= 18000 && k % 100 == 0) { ps.tick(now, false); if (ps.on && on < 0) on = (t - 180) / 60; } }
    printf("  L3 at T0+%.1f min (%.1f min after q)\n", on, on - 15); }
}

int main(int argc, char **argv) {
  if (argc > 1 && argv[1][0] == 'c') { simExtra(); return 0; }
  if (argc < 2 || argv[1][0] == 'a') simPI();
  if (argc < 2 || argv[1][0] == 'b') simL3();
}
