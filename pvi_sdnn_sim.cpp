// PC simulations of the IDH bracelet firmware: PVi / dPVi% / L2 and 5 min SDNN / L1,
// through the real sensors.h + logic.h code (beat detector, PVi windows, PviTracker, HrvWindow).
// Build from the firmware package folder (needs host_tests/Arduino.h):
//   g++ -std=c++17 -O2 -w -DHOST_TEST -I host_tests -I idh_bracelet pvi_sdnn_sim.cpp -o sim2
//   ./sim2 a  PVi accuracy   ./sim2 b  dPVi% / L2 sessions   ./sim2 c  SDNN accuracy / L1
//   ./sim2 e  ectopic beats vs the irregular rhythm check   ./sim2 f  ectopic beats starting during dialysis
#include "logic.h"
#include "sensors.h"
#include <stdio.h>
#include <math.h>
#include <random>
#include <functional>
unsigned long g_ms = 0; bool g_demoMode = false;

static double shape(double p) { return exp(-pow((p - 0.18) / 0.075, 2)) + 0.38 * exp(-pow((p - 0.47) / 0.11, 2)); }
static double P2T() { double mx = -1, mn = 9; for (int i = 0; i < 1000; i++) { double v = shape(i / 1000.0); mx = fmax(mx, v); mn = fmin(mn, v); } return mx - mn; }

// Beat-by-beat generator: each beat has its own interval (ms) and size, so true SDNN and true PVi are known.
struct Gen {
  double dc = 70000, pi = 1.0;               // pulse peak-to-trough as % of DC
  double hr = 72;                            // mean heart rate
  double rsaMs = 0;                          // breathing-linked interval swing (+/- ms)
  double jitterMs = 0;                       // random beat-to-beat interval SD (ms)
  double brHz = 0.25, brDepth = 0.15;        // breathing rate and pulse size swing (+/- fraction)
  double brDepthJitter = 0;                  // breath-to-breath random depth (fraction of brDepth)
  double wander = 0.002, noise = 30;         // breathing-linked DC swing, sensor noise (counts)
  double ectopicEvery = 0, ectopicEarly = 0.7; // a premature beat (interval x ectopicEarly, 60 % size) every N beats
  std::function<double(double)> hrAt, piAt, depthAt, brHzAt;
  std::mt19937 rng{1}; std::normal_distribution<double> nz{0, 1};
  // state
  double beatStart = -1, beatLen = 0.833, beatAmp = 1, brPhase = 0, curDepth = 0.15, lastT = 0; long beatNo = 0;
  std::vector<double> ibis;                  // true intervals (ms) with their end times (s)
  std::vector<double> ibiT;
  void newBeat(double t) {
    double h = hrAt ? hrAt(t) : hr;
    double br = sin(2 * M_PI * brPhase);
    double len = 60.0 / h + (rsaMs * br + jitterMs * nz(rng)) / 1000.0;
    double amp = 1.0 + curDepth * br;
    beatNo++;
    if (ectopicEvery > 0 && beatNo % (long)ectopicEvery == 0) { len *= ectopicEarly; amp *= 0.6; }
    if (beatStart >= 0) { ibis.push_back(beatLen * 1000); ibiT.push_back(t); }
    beatStart = t; beatLen = len; beatAmp = amp;
  }
  long sample(double t, double early) { ectopicEarly = early; return sample(t); }
  long sample(double t) {
    double dt = t - lastT; lastT = t;
    double hz = brHzAt ? brHzAt(t) : brHz;
    double prev = brPhase; brPhase += hz * dt;
    if (floor(brPhase) != floor(prev)) {     // new breath: pick its depth
      double d = depthAt ? depthAt(t) : brDepth;
      curDepth = d * (1 + brDepthJitter * nz(rng));
    }
    if (!depthAt && brDepthJitter == 0) curDepth = brDepth;
    if (depthAt && brDepthJitter == 0) curDepth = depthAt(t);
    if (beatStart < 0 || t - beatStart >= beatLen) newBeat(t);
    double p = (t - beatStart) / beatLen;
    double piNow = piAt ? piAt(t) : pi;
    double ac = piNow / 100.0 * dc / P2T() * beatAmp;
    double base = dc * (1 + wander * sin(2 * M_PI * brPhase + 1.0));
    return (long)(base - ac * shape(p) + noise * nz(rng));
  }
  double trueSdnn(double from, double to) const {
    double s = 0, q = 0; int n = 0;
    for (size_t i = 0; i < ibis.size(); i++) if (ibiT[i] >= from && ibiT[i] < to) { s += ibis[i]; q += ibis[i] * ibis[i]; n++; }
    if (n < 2) return 0; double m = s / n; return sqrt((q - n * m * m) / (n - 1));
  }
};
static double truePvi(double depth) { return 2 * depth / (1 + depth) * 100; }   // (max-min)/max of pulse size over a breath

static void drain(PPGFinger &f) { PPGFinger::RbvPair q; while (f.takeRBVSample(q)) {} unsigned long bt; float ba; while (f.takeBeatAC(bt, ba)) {} float x; while (f.takeRawIbi(x)) {} }

// ---------------------------------------------------------------- A. PVi accuracy
static double devicePvi(Gen &g, double secs, double &sd) {
  PPGFinger f; f.setImuActive(true); double s = 0, q = 0; int n = 0;
  for (long k = 0; k < (long)(secs * 100); k++) {
    double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
    long ir = g.sample(t), red = ir; f.ingestSamples(&red, &ir, 1, now); drain(f);
    if (t >= 120 && k % 100 == 0 && f.pviValid(now)) { double v = f.currentPVi(); s += v; q += v * v; n++; }
  }
  double m = n ? s / n : 0; sd = n > 1 ? sqrt(fmax(0, q / n - m * m)) : 0; return m;
}
static void simPviAccuracy() {
  printf("\n=== A. PVi accuracy: device PVi vs true PVi = (max-min)/max of pulse size over a breath ===\n");
  printf("72 bpm, 15 breaths/min, noise 30, PI 1 %%; device PVi averaged over 120-300 s\n");
  for (double d : {0.05, 0.10, 0.15, 0.20, 0.30}) {
    Gen g; g.brDepth = d; g.rng.seed(3); double sd; double m = devicePvi(g, 300, sd);
    printf("  breathing depth +/-%2.0f %%: true PVi %5.1f %%  device %5.1f +/- %4.1f %%  (x%.2f)\n", d * 100, truePvi(d), m, sd, m / truePvi(d));
  }
  printf("True PVi 26.1 %% (depth +/-15 %%), varying one thing at a time:\n");
  struct V { const char *name; std::function<void(Gen &)> f; } vs[] = {
    {"baseline (72 bpm, 15 /min, noise 30)", [](Gen &) {}},
    {"breathing 9 /min", [](Gen &g) { g.brHz = 0.15; }},
    {"breathing 24 /min", [](Gen &g) { g.brHz = 0.40; }},
    {"heart rate 55 bpm", [](Gen &g) { g.hr = 55; }},
    {"heart rate 110 bpm", [](Gen &g) { g.hr = 110; }},
    {"noise 150 counts", [](Gen &g) { g.noise = 150; }},
    {"PI 0.3 %, noise 150", [](Gen &g) { g.pi = 0.3; g.noise = 150; }},
    {"breathing light level swing 1 % (not 0.2)", [](Gen &g) { g.wander = 0.01; }},
    {"breath-to-breath depth varies +/-50 %", [](Gen &g) { g.brDepthJitter = 0.5; }},
    {"interval swing with breathing +/-40 ms", [](Gen &g) { g.rsaMs = 40; }},
  };
  for (auto &v : vs) { Gen g; g.rng.seed(4); v.f(g); double sd; double m = devicePvi(g, 300, sd); printf("  %-44s device %5.1f +/- %4.1f %%  (x%.2f)\n", v.name, m, sd, m / truePvi(0.15)); }
}

// ---------------------------------------------------------------- B. dPVi% / L2 sessions
struct Res { double ref = 0, dMin = 1e9, dMax = -1e9, l2On = -1, l2Off = -1, refAt = -1; int l2Events = 0; double sdnn = 0; bool sdnnValid = false; bool l1 = false; };
// finger on at t=0, baseline 5 min (Stage 1), T0 at t0Min, L2 judged from T0+60.
static Res session(Gen &g, double totalMin, double t0Min = 10, std::function<void(double, PPGFinger &)> imu = nullptr, bool printEvery = false) {
  PPGFinger f; f.setImuActive(true); PviTracker pv; IrregularDetector irr; Res r; bool was = false;
  for (long k = 0; k < (long)(totalMin * 6000); k++) {
    double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
    bool moving = false;
    if (imu) { imu(t, f); moving = f.motionBlanked(); }
    long ir = g.sample(t), red = ir; f.ingestSamples(&red, &ir, 1, now);
    PPGFinger::RbvPair q; while (f.takeRBVSample(q)) {} unsigned long bt; float ba; while (f.takeBeatAC(bt, ba)) {}
    float x; while (f.takeRawIbi(x)) irr.push(x);
    if (k % 100 == 0) {
      irr.update(now); f.setQualityGate(!irr.on);
      double tMin = t / 60;
      if (fabs(tMin - 5.0) < 0.009) { r.sdnn = f.hrvSDNN(); r.sdnnValid = f.hrvValid(); r.l1 = f.hrvValid() && f.hrvSDNN() <= THRESH_HRV_SDNN_MIN; }
      bool valid = f.fingerPresent() && f.pviValid(now) && !irr.on && !moving;
      bool due = tMin >= t0Min + 60;
      pv.tick(now, valid, f.currentPVi(), due);
      if (pv.refSet && r.refAt < 0) { r.refAt = tMin; r.ref = pv.ref; }
      if (due && pv.dValid()) { r.dMin = fmin(r.dMin, pv.dPct()); r.dMax = fmax(r.dMax, pv.dPct()); }
      if (pv.l2On && !was) { r.l2Events++; if (r.l2On < 0) r.l2On = tMin - t0Min; }
      if (!pv.l2On && was && r.l2Off < 0) r.l2Off = tMin - t0Min;
      was = pv.l2On;
      if (printEvery && k % 60000 == 0) printf("    T0%+6.1f min  PVi %.1f  track %.1f  dPVi %+.1f  L2 %d\n", tMin - t0Min, f.currentPVi(), pv.track, pv.dPct(), pv.l2On);
    }
  }
  return r;
}
static const char *fm(double v, char *b) { if (v < 0) snprintf(b, 20, "never"); else snprintf(b, 20, "T0+%.1f min", v); return b; }
static void simL2() {
  printf("\n=== B. dPVi%% and L2 through the full pipeline (finger on at 0, T0 at 10 min, L2 judged from T0+60) ===\n");
  printf("Breathing depth +/-15 %% (true PVi 26.1 %%), 72 bpm, 15 /min, noise 30, PI 1 %%, accelerometer present\n");
  // depth that gives a chosen true PVi rise
  auto depthFor = [](double pviPct) { double p = pviPct / 100; return p / (2 - p); };
  double base = depthFor(truePvi(0.15));
  auto ramp = [](double t, double t0, double t1, double a, double b) { double m = t / 60; if (m < t0) return a; if (m > t1) return b; return a + (b - a) * (m - t0) / (t1 - t0); };
  char b1[20], b2[20];
  struct Sc { const char *name; std::function<void(Gen &)> f; double mins; };
  Sc sc[] = {
    {"stable 3 h", [](Gen &) {}, 190},
    {"PVi rises 50 % (26 -> 39) over T0+20..50", [=](Gen &g) { double d1 = depthFor(truePvi(0.15) * 1.5); g.depthAt = [=](double t) { return ramp(t, 30, 60, 0.15, d1); }; }, 100},
    {"PVi rises 20 % (26 -> 31) over T0+20..50", [=](Gen &g) { double d1 = depthFor(truePvi(0.15) * 1.2); g.depthAt = [=](double t) { return ramp(t, 30, 60, 0.15, d1); }; }, 100},
    {"PVi rises 30 % over T0+70..100 (after T+60)", [=](Gen &g) { double d1 = depthFor(truePvi(0.15) * 1.3); g.depthAt = [=](double t) { return ramp(t, 80, 110, 0.15, d1); }; }, 130},
    {"PVi rises 50 % then back by T0+90..100", [=](Gen &g) { double d1 = depthFor(truePvi(0.15) * 1.5); g.depthAt = [=](double t) { double m = t / 60; if (m < 30) return 0.15; if (m < 60) return ramp(t, 30, 60, 0.15, d1); if (m < 100) return ramp(t, 100, 110, d1, 0.15); return ramp(t, 100, 110, d1, 0.15); }; }, 140},
    {"breathing 15 -> 24 /min over T0+20..50 (depth same)", [=](Gen &g) { g.brHzAt = [=](double t) { return ramp(t, 30, 60, 0.25, 0.40); }; }, 100},
    {"breathing 15 -> 9 /min over T0+20..50 (depth same)", [=](Gen &g) { g.brHzAt = [=](double t) { return ramp(t, 30, 60, 0.25, 0.15); }; }, 100},
    {"heart rate 72 -> 110 over T0+20..50 (depth same)", [=](Gen &g) { g.hrAt = [=](double t) { return ramp(t, 30, 60, 72, 110); }; }, 100},
    {"pulse size falls 40 % over T0+20..50 (depth same)", [=](Gen &g) { g.piAt = [=](double t) { return ramp(t, 30, 60, 1.0, 0.6); }; }, 100},
    {"PI 0.3 %, noise 150, stable", [](Gen &g) { g.pi = 0.3; g.noise = 150; }, 100},
    {"breath-to-breath depth +/-50 %, stable", [](Gen &g) { g.brDepthJitter = 0.5; }, 130},
    {"ectopic beat every 20 beats, stable", [](Gen &g) { g.ectopicEvery = 20; }, 100},
  };
  (void)base;
  printf("%-52s %8s %9s %14s %14s %14s\n", "scenario", "ref PVi", "ref at", "dPVi% range", "L2 on", "L2 off");
  for (auto &s : sc) {
    Gen g; g.rng.seed(11); s.f(g); Res r = session(g, s.mins);
    printf("%-52s %8.1f %6.1f min %+6.1f..%+5.1f %14s %14s\n", s.name, r.ref, r.refAt, r.dMin > 1e8 ? 0 : r.dMin, r.dMax < -1e8 ? 0 : r.dMax, fm(r.l2On, b1), fm(r.l2Off, b2));
  }
  { Gen g; g.rng.seed(12);
    auto imu = [](double t, PPGFinger &f) { double tt = fmod(t, 180); if (tt < 20) f.setExternalMotionUntil(g_ms + IMU_HOLD_MS); };
    g.wander = 0.002; Res r = session(g, 100, 10, imu);
    printf("%-52s %8.1f %6.1f min %+6.1f..%+5.1f %14s %14s\n", "stable, hand moves 20 s every 3 min (IMU)", r.ref, r.refAt, r.dMin, r.dMax, fm(r.l2On, b1), fm(r.l2Off, b2)); }
  // false L2 rate over seeds, realistic breath variability
  for (double jit : {0.3, 0.5}) {
    int fa = 0; double worst = -1e9;
    for (int s = 0; s < 20; s++) { Gen g; g.rng.seed(300 + s); g.brDepthJitter = jit; Res r = session(g, 130); if (r.l2On >= 0) fa++; worst = fmax(worst, r.dMax); }
    printf("20 stable runs, breath depth varies +/-%2.0f %% (T0+60..120): L2 in %d, highest dPVi%% %+.1f\n", jit * 100, fa, worst);
  }
}

// ---------------------------------------------------------------- C. SDNN accuracy and L1
static void simSdnn() {
  printf("\n=== C. SDNN (5 min) accuracy: device vs true SDNN of the generated beat intervals over the same 5 min ===\n");
  printf("PI 1 %%, noise 30, breathing 15 /min; intervals = mean + breathing swing + random beat-to-beat jitter\n");
  struct Row { double hr, rsa, jit; };
  Row rows[] = { {72, 0, 5}, {72, 10, 8}, {72, 20, 10}, {72, 25, 15}, {72, 40, 20}, {72, 80, 30}, {55, 20, 10}, {100, 20, 10}, {110, 10, 5} };
  for (auto &rw : rows) {
    Gen g; g.hr = rw.hr; g.rsaMs = rw.rsa; g.jitterMs = rw.jit; g.rng.seed(5);
    PPGFinger f; f.setImuActive(true); double dev = 0; bool valid = false;
    for (long k = 0; k < 6 * 6000 + 100; k++) { double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
      long ir = g.sample(t), red = ir; f.ingestSamples(&red, &ir, 1, now); drain(f);
      if (k == 6 * 6000) { dev = f.hrvSDNN(); valid = f.hrvValid(); } }
    double tr = g.trueSdnn(60, 360);
    printf("  %3.0f bpm, swing +/-%2.0f ms, jitter %2.0f ms: true %5.1f ms  device %5.1f ms (%s)  diff %+.1f ms\n", rw.hr, rw.rsa, rw.jit, tr, dev, valid ? "valid" : "not valid", dev - tr);
  }
  printf("Disturbances (72 bpm, swing +/-20 ms, jitter 10 ms):\n");
  struct D { const char *name; std::function<void(Gen &)> f; std::function<void(double, PPGFinger &)> imu; } ds[] = {
    {"noise 150 counts", [](Gen &g) { g.noise = 150; }, nullptr},
    {"PI 0.3 %, noise 150", [](Gen &g) { g.pi = 0.3; g.noise = 150; }, nullptr},
    {"PI 0.15 %, noise 150", [](Gen &g) { g.pi = 0.15; g.noise = 150; }, nullptr},
    {"ectopic beat every 20 beats", [](Gen &g) { g.ectopicEvery = 20; }, nullptr},
    {"ectopic beat every 8 beats", [](Gen &g) { g.ectopicEvery = 8; }, nullptr},
    {"hand moves 20 s every 3 min (IMU)", [](Gen &) {}, [](double t, PPGFinger &f) { if (fmod(t, 180) < 20) f.setExternalMotionUntil(g_ms + IMU_HOLD_MS); }},
    {"hand moves 40 s every 2 min (IMU)", [](Gen &) {}, [](double t, PPGFinger &f) { if (fmod(t, 120) < 40) f.setExternalMotionUntil(g_ms + IMU_HOLD_MS); }},
  };
  for (auto &d : ds) {
    Gen g; g.rsaMs = 20; g.jitterMs = 10; g.rng.seed(6); d.f(g);
    PPGFinger f; f.setImuActive(true); double dev = 0, cov = 0; bool valid = false;
    for (long k = 0; k < 6 * 6000 + 100; k++) { double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
      if (d.imu) d.imu(t, f);
      long ir = g.sample(t), red = ir; f.ingestSamples(&red, &ir, 1, now); drain(f);
      if (k == 6 * 6000) { dev = f.hrvSDNN(); valid = f.hrvValid(); cov = f.hrvCover(); } }
    double tr = g.trueSdnn(60, 360);
    printf("  %-36s true %5.1f ms  device %5.1f ms  cover %3.0f %% (%s)\n", d.name, tr, dev, cov * 100, valid ? "valid" : "NOT valid");
  }
  printf("L1 from SDNN near the 24 ms cut-off (20 runs each, 72 bpm, jitter only):\n");
  for (double jit : {18.0, 22.0, 24.0, 26.0, 30.0}) {
    int flagged = 0, validN = 0; double sumErr = 0;
    for (int s = 0; s < 20; s++) {
      Gen g; g.jitterMs = jit; g.rng.seed(400 + s);
      PPGFinger f; f.setImuActive(true); double dev = 0; bool valid = false;
      for (long k = 0; k < 6 * 6000 + 100; k++) { double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
        long ir = g.sample(t), red = ir; f.ingestSamples(&red, &ir, 1, now); drain(f);
        if (k == 6 * 6000) { dev = f.hrvSDNN(); valid = f.hrvValid(); } }
      double tr = g.trueSdnn(60, 360);
      if (valid) { validN++; sumErr += dev - tr; if (dev <= THRESH_HRV_SDNN_MIN) flagged++; }
      (void)tr;
    }
    printf("  true SDNN about %2.0f ms: SDNN flag (<= 24 ms) in %2d of %2d valid runs, mean device error %+.1f ms\n", jit, flagged, validN, validN ? sumErr / validN : 0);
  }
}

// ectopic beats: does the irregular rhythm check hide SDNN, as the bracelet does?
static void simEctopicIrr() {
  printf("\nEctopic beats with the irregular rhythm check running (72 bpm, swing +/-20 ms, jitter 10 ms):\n");
  for (double every : {0.0, 40.0, 20.0, 12.0, 8.0}) for (double early : {0.7, 0.8}) {
    if (every == 0 && early == 0.8) continue;
    Gen g; g.rsaMs = 20; g.jitterMs = 10; g.ectopicEvery = every; g.rng.seed(7);
    PPGFinger f; f.setImuActive(true); IrregularDetector irr; int irrSec = 0, n = 0; double dev = 0; bool valid = false;
    struct E { double e; } ; (void)early;
    for (long k = 0; k < 6 * 6000 + 100; k++) { double t = k * 0.01; unsigned long now = 1000 + k * 10; g_ms = now;
      long ir = g.sample(t, early), red = ir; f.ingestSamples(&red, &ir, 1, now);
      PPGFinger::RbvPair q; while (f.takeRBVSample(q)) {} unsigned long bt; float ba; while (f.takeBeatAC(bt, ba)) {}
      float x; while (f.takeRawIbi(x)) irr.push(x);
      if (k % 100 == 0) { irr.update(now); f.setQualityGate(!irr.on); if (t >= 60) { n++; if (irr.on) irrSec++; } }
      if (k == 6 * 6000) { dev = f.hrvSDNN(); valid = f.hrvValid() && !irr.on; } }
    double tr = g.trueSdnn(60, 360);
    if (every == 0) printf("  none                         true SDNN %5.1f ms  shown %s %5.1f  irregular flag %3.0f %% of time\n", tr, valid ? "yes" : "no ", dev, 100.0 * irrSec / n);
    else printf("  every %2.0f beats, %2.0f %% early  true SDNN %5.1f ms (normal beats only about 18)  shown %s %5.1f  irregular flag %3.0f %% of time\n", every, early * 100, tr, valid ? "yes" : "no ", dev, 100.0 * irrSec / n);
  }
}

int main(int argc, char **argv) {
  if (argc > 1 && argv[1][0] == 'e') { simEctopicIrr(); return 0; }
  if (argc > 1 && argv[1][0] == 'f') {   // ectopic beats that start during dialysis
    printf("\nEctopic beats starting at T0+30 (stable breathing), L2 judged from T0+60:\n");
    for (double every : {40.0, 20.0, 10.0}) { Gen g; g.rng.seed(11); g.ectopicEvery = 0;
      Gen *gp = &g; g.hrAt = [gp, every](double t) { gp->ectopicEvery = t / 60 >= 40 ? every : 0; return gp->hr; };
      Res r = session(g, 100); char b1[20], b2[20];
      printf("  one every %2.0f beats: ref PVi %.1f  dPVi%% %+.1f..%+.1f  L2 on %s\n", every, r.ref, r.dMin, r.dMax, fm(r.l2On, b1)); (void)b2; }
    return 0; }
  char m = argc > 1 ? argv[1][0] : 'x';
  if (m == 'a' || m == 'x') simPviAccuracy();
  if (m == 'b' || m == 'x') simL2();
  if (m == 'c' || m == 'x') simSdnn();
}
