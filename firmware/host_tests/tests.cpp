// Host tests for idh_bracelet: run on a PC, no Arduino needed.
//   g++ -std=c++17 -O1 -Wall -DHOST_TEST -I host_tests -I idh_bracelet host_tests/tests.cpp -o tests && ./tests
//   ./tests DATA_DIR    also checks the Hb features/model against Python (DATA_DIR =
//                       handoff_bundle/data/abuzairi_2023_mendeley, with training/*.csv)
// Covers: screen strings, button map, alarm gates / SIGNAL POOR / buzzer, sample clock, PVi
// reference, NO PULSE, finger contact settling, accelerometer, RBV rate / L3 / simulation.
#include "logic.h"
#include "sensors.h"
#include "rbv.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <vector>
#include <random>
#include <string>

unsigned long g_ms = 0;
bool g_demoMode = false;
uint8_t g_uiLang = 0;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) g_pass++; else { g_fail++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// ------------------------------------------------------------------ strings
static void test_strings() {
  size_t maxEn = 0, maxId = 0;
  for (int i = 0; i < UI_STR_COUNT; i++) {
    char b[64];
    const char *en = UI_TEXT_EN[i], *id = UI_TEXT_ID[i];
    if (strstr(en, "%u")) { snprintf(b, sizeof b, en, 999u, 999u); en = b; }
    size_t le = strlen(en); if (le > maxEn) maxEn = le;
    CHECK(le <= UI_COLS, "EN string %d too long (%zu): %s", i, le, en);
    char b2[64];
    if (strstr(id, "%u")) { snprintf(b2, sizeof b2, id, 999u, 999u); id = b2; }
    size_t li = strlen(id); if (li > maxId) maxId = li;
    CHECK(li <= UI_COLS, "ID string %d too long (%zu): %s", i, li, id);
    for (const char *p = en; *p; p++) CHECK((unsigned char)*p >= 32 && (unsigned char)*p < 127 && *p != '\xe2', "non-ASCII in EN %d", i);
    for (const char *p = id; *p; p++) CHECK((unsigned char)*p >= 32 && (unsigned char)*p < 127, "non-ASCII in ID %d", i);
  }
  printf("strings: %d strings, longest EN %zu, ID %zu (limit %d)\n", (int)UI_STR_COUNT, maxEn, maxId, UI_COLS);
}

// ------------------------------------------------------------------ buttons
static BtnAction rel(ButtonFsm &f, unsigned long hold, Stage s, bool ringing, unsigned long now) {
  BtnContext c; c.stage = s; c.alarmRinging = ringing; c.t0Fix = false; return f.onRelease(hold, c, now);
}
static BtnAction tk(ButtonFsm &f, unsigned long now, Stage s = STAGE_2_MONITORING, bool ringing = false) {
  BtnContext c; c.stage = s; c.alarmRinging = ringing; c.t0Fix = false; return f.tick(now, c);
}
static void test_shutdown_and_usb() {
  unsigned long t = 200000;
  { // two 6 s holds within 10 s
    ButtonFsm f;
    CHECK(rel(f, 5999, STAGE_2_MONITORING, false, t) == BA_ASK_NEW_PATIENT && !f.shutPending, "5.9 s is still new patient");
    f.reset();
    CHECK(rel(f, 6000, STAGE_2_MONITORING, false, t) == BA_ASK_SHUTDOWN && f.shutPending && !f.pending, "first 6 s asks");
    CHECK(rel(f, 6000, STAGE_2_MONITORING, false, t + 3000) == BA_DO_SHUTDOWN && !f.shutPending, "second 6 s shuts down");
  }
  { // second hold too short / too late / clicks / timeout
    ButtonFsm f; rel(f, 7000, STAGE_1_BASELINE, false, t);
    CHECK(rel(f, 3000, STAGE_1_BASELINE, false, t + 2000) == BA_CANCELLED && !f.shutPending, "short second hold cancels");
    rel(f, 6000, STAGE_1_BASELINE, false, t + 5000);
    CHECK(rel(f, 6500, STAGE_1_BASELINE, false, t + 5000 + BTN_SHUTDOWN_WINDOW_MS) == BA_CANCELLED, "late second hold cancels");
    rel(f, 6000, STAGE_1_BASELINE, false, t + 30000);
    CHECK(rel(f, 100, STAGE_1_BASELINE, false, t + 31000) == BA_NONE && f.shutPending && f.clicks == 0, "clicks ignored while open");
    CHECK(tk(f, t + 30000 + BTN_SHUTDOWN_WINDOW_MS - 1) == BA_NONE && f.shutPending, "open until 10 s");
    CHECK(tk(f, t + 30000 + BTN_SHUTDOWN_WINDOW_MS) == BA_CANCELLED && !f.shutPending, "timeout cancels");
  }
  { // works while an alarm rings; a 2 s hold still dismisses
    ButtonFsm f;
    CHECK(rel(f, 2500, STAGE_2_MONITORING, true, t) == BA_DISMISS, "ringing: 2.5 s dismiss");
    CHECK(rel(f, 6000, STAGE_2_MONITORING, true, t + 100) == BA_ASK_SHUTDOWN, "ringing: 6 s asks shutdown");
    CHECK(rel(f, 6000, STAGE_2_MONITORING, true, t + 200) == BA_DO_SHUTDOWN, "ringing: second 6 s shuts down");
  }
  { // a pending new-patient prompt is cancelled by a 6 s hold, not turned into a shutdown
    ButtonFsm f; rel(f, 3000, STAGE_2_MONITORING, false, t);
    CHECK(rel(f, 6000, STAGE_2_MONITORING, false, t + 500) == BA_CANCELLED && !f.pending && !f.shutPending, "6 s cancels new patient prompt");
  }
  { // USB sense: 2 s to lose, 1 s to come back, flicker ignored
    UsbSense u; u.reset(true, 0);
    u.update(false, 1000, PWR_LOSS_MS, PWR_BACK_MS); CHECK(!u.lost(), "not lost at once");
    u.update(false, 2999, PWR_LOSS_MS, PWR_BACK_MS); CHECK(!u.lost(), "not lost at 1.999 s");
    u.update(false, 3000, PWR_LOSS_MS, PWR_BACK_MS); CHECK(u.lost(), "lost after 2 s");
    u.update(true, 4000, PWR_LOSS_MS, PWR_BACK_MS);  CHECK(u.lost(), "back not yet");
    u.update(true, 5000, PWR_LOSS_MS, PWR_BACK_MS);  CHECK(!u.lost(), "back after 1 s");
    u.update(false, 6000, PWR_LOSS_MS, PWR_BACK_MS); u.update(true, 7000, PWR_LOSS_MS, PWR_BACK_MS);
    u.update(false, 8000, PWR_LOSS_MS, PWR_BACK_MS); u.update(false, 9999, PWR_LOSS_MS, PWR_BACK_MS);
    CHECK(!u.lost(), "flicker restarts the timer");
  }
  { // power gate: rings, dismiss, silent for the cooldown, rings again; cable back resets
    AlarmGate g; unsigned long cd = 600000UL;
    g.update(true, 1000); CHECK(g.ringing && g.justRang, "rings");
    CHECK(g.dismiss(2000, cd) && !g.ringing, "dismissed");
    g.update(true, 2000 + cd - 1); CHECK(!g.ringing, "silent in cooldown");
    g.update(true, 2000 + cd); CHECK(g.ringing, "rings again after cooldown");
    CHECK(g.phaseOn(2000 + cd, BEEP_PWR_ON_MS, BEEP_PWR_OFF_MS) && !g.phaseOn(2000 + cd + BEEP_PWR_ON_MS, BEEP_PWR_ON_MS, BEEP_PWR_OFF_MS), "long beep pattern");
  }
  printf("shutdown + usb sense checked\n");
}

static void test_buttons() {
  const Stage S[3] = { STAGE_1_BASELINE, STAGE_WAIT_T0, STAGE_2_MONITORING };
  unsigned long t = 100000;
  // single tap: does nothing (one-page screen)
  for (int si = 0; si < 3; si++) {
    ButtonFsm f;
    CHECK(rel(f, 80, S[si], false, t) == BA_NONE, "tap release none");
    CHECK(tk(f, t + BTN_CLICK_GAP_MS + 1, S[si]) == BA_NONE, "single tap does nothing stage %d", si);
    CHECK(tk(f, t + 2000, S[si]) == BA_NONE, "still nothing");
  }
  // 3 quick taps: rotate, decided after the gap; 2 or 4 taps do nothing; works during an alarm
  for (int ring = 0; ring < 2; ring++) {
    for (int n = 2; n <= 4; n++) {
      ButtonFsm f; BtnAction a = BA_NONE;
      for (int k = 0; k < n; k++) { BtnAction r = rel(f, 80, STAGE_2_MONITORING, ring, t + k * 300); if (r != BA_NONE) a = r; }
      unsigned long last = t + (n - 1) * 300;
      CHECK(tk(f, last + BTN_CLICK_GAP_MS, STAGE_2_MONITORING, ring) == BA_NONE, "not decided before gap");
      BtnAction g = tk(f, last + BTN_CLICK_GAP_MS + 1, STAGE_2_MONITORING, ring);
      CHECK(a == BA_NONE, "%d taps: nothing on release", n);
      CHECK(g == (n == BTN_ROTATE_CLICKS ? BA_ROTATE : BA_NONE), "%d taps ring=%d -> %d", n, ring, (int)g);
    }
  }
  {   // 3 taps with a slow gap = no rotate
    ButtonFsm f;
    rel(f, 80, STAGE_2_MONITORING, false, t); rel(f, 80, STAGE_2_MONITORING, false, t + 300);
    CHECK(tk(f, t + 300 + BTN_CLICK_GAP_MS + 1) == BA_NONE, "2 taps then pause: nothing");
    rel(f, 80, STAGE_2_MONITORING, false, t + 1500);
    CHECK(tk(f, t + 1500 + BTN_CLICK_GAP_MS + 1) == BA_NONE, "late third tap starts a new series");
  }
  {   // 5 taps: language only, never a rotate
    ButtonFsm f; int lang = 0, rot = 0;
    for (int k = 0; k < 5; k++) { BtnAction r = rel(f, 80, STAGE_2_MONITORING, false, t + k * 300); if (r == BA_TOGGLE_LANG) lang++; if (r == BA_ROTATE) rot++; }
    for (unsigned long q = t + 1200; q < t + 4000; q += 50) { BtnAction r = tk(f, q); if (r == BA_ROTATE) rot++; }
    CHECK(lang == 1 && rot == 0, "5 taps: lang %d rot %d", lang, rot);
  }
  // 1-3 s holds: T0 actions; nothing in Stage 2
  for (unsigned long h : {1000UL, 2000UL, 2999UL}) {
    ButtonFsm f;
    CHECK(rel(f, h, STAGE_1_BASELINE, false, t) == BA_ARM_T0, "stage1 hold %lu", h);
    CHECK(rel(f, h, STAGE_WAIT_T0, false, t) == BA_START_T0, "wait hold %lu", h);
    CHECK(rel(f, h, STAGE_2_MONITORING, false, t) == BA_NONE, "stage2 hold %lu", h);
  }
  // alarm ringing: >= 2 s dismiss, shorter holds nothing, very long holds still only dismiss
  {
    ButtonFsm f;
    CHECK(rel(f, 1999, STAGE_2_MONITORING, true, t) == BA_NONE, "1.999 s no dismiss");
    CHECK(rel(f, 2000, STAGE_2_MONITORING, true, t) == BA_DISMISS, "2 s dismiss");
    CHECK(rel(f, 5999, STAGE_2_MONITORING, true, t) == BA_DISMISS && !f.pending, "5.9 s during alarm: dismiss, no new patient");
  }
  // new patient: hold 3 s, then double-click
  {
    ButtonFsm f;
    CHECK(rel(f, 3000, STAGE_2_MONITORING, false, t) == BA_ASK_NEW_PATIENT && f.pending, "ask new");
    CHECK(rel(f, 60, STAGE_2_MONITORING, false, t + 1000) == BA_NONE && f.confirmClicks == 1, "first click");
    CHECK(rel(f, 60, STAGE_2_MONITORING, false, t + 1300) == BA_DO_NEW_PATIENT && !f.pending, "double-click confirms");
    CHECK(tk(f, t + 2000) == BA_NONE, "no page flip after confirm");
  }
  {
    ButtonFsm f;   // two slow clicks do not confirm; the prompt times out
    CHECK(rel(f, 3500, STAGE_1_BASELINE, false, t) == BA_ASK_NEW_PATIENT, "ask");
    CHECK(rel(f, 60, STAGE_1_BASELINE, false, t + 1000) == BA_NONE, "click 1");
    CHECK(tk(f, t + 1600, STAGE_1_BASELINE) == BA_NONE && f.confirmClicks == 0 && f.pending, "slow: reset dots, still pending");
    CHECK(rel(f, 60, STAGE_1_BASELINE, false, t + 2000) == BA_NONE, "click 2 alone");
    CHECK(tk(f, t + 4999, STAGE_1_BASELINE) == BA_NONE, "not yet cancelled");
    CHECK(tk(f, t + 5000, STAGE_1_BASELINE) == BA_CANCELLED && !f.pending, "cancelled at 5 s");
    CHECK(tk(f, t + 6000, STAGE_1_BASELINE) == BA_NONE, "cancel once");
  }
  {
    ButtonFsm f;   // a hold while the prompt is open cancels it
    CHECK(rel(f, 3000, STAGE_2_MONITORING, false, t) == BA_ASK_NEW_PATIENT, "ask");
    CHECK(rel(f, 1500, STAGE_2_MONITORING, false, t + 500) == BA_CANCELLED && !f.pending, "hold cancels");
  }
  {
    ButtonFsm f;   // clicks after the deadline (tick not yet run): cancelled, never confirmed
    CHECK(rel(f, 3000, STAGE_2_MONITORING, false, t) == BA_ASK_NEW_PATIENT, "ask");
    CHECK(rel(f, 60, STAGE_2_MONITORING, false, t + 5000) == BA_CANCELLED, "late click cancels");
  }
  // double-click without the prompt does nothing (no page flip, no new patient)
  {
    ButtonFsm f;
    CHECK(rel(f, 60, STAGE_2_MONITORING, false, t) == BA_NONE && rel(f, 60, STAGE_2_MONITORING, false, t + 300) == BA_NONE, "dbl");
    CHECK(tk(f, t + 900) == BA_NONE, "double-click without prompt: nothing");
  }
  // 5 quick clicks: language, any stage and during an alarm
  for (int ring = 0; ring < 2; ring++) {
    ButtonFsm f; BtnAction last = BA_NONE;
    for (int i = 0; i < 5; i++) last = rel(f, 70, STAGE_2_MONITORING, ring, t + i * 300);
    CHECK(last == BA_TOGGLE_LANG, "5 clicks -> language (ringing=%d)", ring);
    CHECK(tk(f, t + 3000, STAGE_2_MONITORING, ring) == BA_NONE, "no page flip after language");
  }
  {
    ButtonFsm f; BtnAction last = BA_NONE;   // a gap breaks the series
    for (int i = 0; i < 5; i++) last = rel(f, 70, STAGE_2_MONITORING, false, t + i * 300 + (i == 3 ? 400 : 0));
    CHECK(last == BA_NONE, "broken series -> no language");
  }
  // previews
  BtnContext c1{STAGE_1_BASELINE, false}, c2{STAGE_WAIT_T0, false}, c4{STAGE_2_MONITORING, false}, cr{STAGE_2_MONITORING, true};
  CHECK(ButtonFsm::preview(500, c2) == PV_NONE, "pv none");
  CHECK(ButtonFsm::preview(1000, c1) == PV_ARM, "pv arm");
  CHECK(ButtonFsm::preview(1000, c2) == PV_START, "pv start");
  CHECK(ButtonFsm::preview(1000, c4) == PV_NONE, "pv none stage2");
  CHECK(ButtonFsm::preview(3000, c4) == PV_NEW, "pv new");
  CHECK(ButtonFsm::preview(1999, cr) == PV_NONE && ButtonFsm::preview(2000, cr) == PV_DISMISS, "pv dismiss");
  CHECK(ButtonFsm::preview(5999, cr) == PV_DISMISS && ButtonFsm::preview(6000, cr) == PV_SHUT && ButtonFsm::preview(6000, c4) == PV_SHUT && ButtonFsm::preview(5999, c4) == PV_NEW, "pv dismiss long / shut");
  printf("buttons: taps, holds, dismiss, new patient double-click, language clicks checked\n");
}

// ------------------------------------------------------------------ alarms / signal poor / buzzer
static void test_trackers() {
  const unsigned long CD = 600000;
  AlarmGate g; unsigned long t = 1000;
  g.update(false, t); CHECK(!g.ringing && !g.active, "idle");
  g.update(true, t); CHECK(g.ringing && g.justRang && g.ringStartMs == t, "rings");
  g.update(true, t + 100); CHECK(g.ringing && !g.justRang, "keeps ringing");
  CHECK(g.phaseOn(t, 500, 500) && g.phaseOn(t + 499, 500, 500) && !g.phaseOn(t + 500, 500, 500) && g.phaseOn(t + 1000, 500, 500), "phase");
  CHECK(g.dismiss(t + 2000, CD) && !g.ringing && g.silenced, "dismiss");
  CHECK(!g.dismiss(t + 2001, CD), "second dismiss no-op");
  g.update(true, t + 2000 + CD - 1); CHECK(!g.ringing && g.coolingDown(t + 2000 + CD - 1), "silent during cooldown");
  CHECK(g.cooldownLeftMs(t + 2000 + CD - 60000) == 60000, "cooldown left");
  g.update(true, t + 2000 + CD); CHECK(g.ringing && g.justRang, "rings again after cooldown");
  // clears and comes back inside the cooldown: stays silent until the cooldown ends
  CHECK(g.dismiss(t + 700000, CD), "dismiss 2");
  g.update(false, t + 710000); CHECK(!g.active && !g.ringing, "cleared");
  g.update(true, t + 720000); CHECK(g.active && !g.ringing, "back inside cooldown: silent");
  g.update(true, t + 700000 + CD); CHECK(g.ringing, "rings when cooldown ends");
  // clears after cooldown, comes back later: rings at once
  g.update(false, t + 2000000); g.update(true, t + 2000100); CHECK(g.ringing, "new episode rings");
  g.reset(); CHECK(!g.ringing && !g.silenced && !g.active, "reset");

  // SIGNAL POOR (demo-like numbers: 20 s)
  SignalPoorTracker sp; const unsigned long P = 20000; unsigned long t0 = 1000000, now = t0;
  sp.start(t0);
  bool poorSeen = false; unsigned long lastWin = 0;
  for (; now < t0 + 15000; now += 100) { if ((now - t0) % 5000 == 0 && now != t0) lastWin = now; sp.update(now, true, true, lastWin, true, P); poorSeen |= sp.poor; }
  CHECK(!poorSeen, "no poor while clean");
  unsigned long offAt = now; unsigned long setAt = 0; lastWin = now;
  for (; now < offAt + 25000; now += 100) { sp.update(now, true, false, lastWin, false, P); if (sp.justSet) setAt = now; }
  CHECK(sp.poor && setAt != 0, "poor set");
  CHECK(setAt - offAt >= 19900 && setAt - offAt <= 20200, "poor after ~20 s (%lu)", setAt - offAt);
  int sets = 0; for (int i = 0; i < 100; i++) { now += 100; sp.update(now, true, false, lastWin, false, P); sets += sp.justSet; }
  CHECK(sets == 0, "set only once per episode");
  unsigned long refit = now; unsigned long clearedAt = 0;
  for (; now < refit + 40000; now += 100) {
    if ((now - refit) >= 6000 && (now - refit) % 5000 == 1000) lastWin = now;
    bool rbvOk = lastWin >= refit && (now - lastWin) <= 30000;
    sp.update(now, true, true, lastWin, rbvOk, P);
    if (sp.justCleared) clearedAt = now;
  }
  CHECK(clearedAt != 0 && clearedAt - refit >= 29900 && clearedAt - refit <= 30300, "cleared after 30 s clean (%lu)", clearedAt - refit);
  SignalPoorTracker s2; s2.start(t0); bool set2 = false;
  for (now = t0; now < t0 + 25000; now += 100) { s2.update(now, true, true, 0, false, P); set2 |= s2.justSet; }
  CHECK(set2, "poor from missing RBV windows");
  SignalPoorTracker s3; s3.start(t0);
  s3.update(t0 + 1000, true, true, t0 + 1010, true, P); CHECK(!s3.poor, "future lastValid ok");
  SignalPoorTracker s4; s4.start(t0); s4.update(t0 + 999999, false, false, 0, false, P); CHECK(!s4.poor, "not in stage 2");

  // buzzer patterns (active buzzer: on/off)
  BeepPlayer b; b.start(PAT_STARTUP, 0); CHECK(b.on(99) && !b.on(100) && !b.busy(), "startup 100 ms");
  b.start(PAT_L3, 0);
  CHECK(b.on(0) && b.on(499) && !b.on(500) && !b.on(999) && b.on(1000) && b.on(600000), "L3 0.5/0.5 repeats");
  b.start(PAT_TECH, 0);
  CHECK(b.on(999) && !b.on(1000) && !b.on(1999) && b.on(2000) && b.busy(), "tech 1/1 repeats");
  b.stop(); CHECK(!b.on(5000), "stop");
  printf("trackers: alarm gate + cooldown, SIGNAL POOR set/clear, buzzer patterns checked\n");
}

// ------------------------------------------------------------------ sample clock / PPGFinger
// Synthetic raw IR for a 75 bpm pulse (period 80 samples = 800 ms at 100 sps), with mild breathing modulation.
static double g_mod = 0.0;                         // breathing modulation depth used by the clock tests
static long synthIR(long k, double bpm = 75.0, double modDepth = -1.0) {
  if (modDepth < 0) modDepth = g_mod;
  double t = k * 0.01;
  double ph = fmod(t * bpm / 60.0, 1.0);
  double pulse = 0.5 * (1.0 - cos(2.0 * M_PI * ph));            // 0..1, one smooth bump per beat
  double amp = 900.0 * (1.0 + modDepth * sin(2.0 * M_PI * t / 4.0));
  return (long)(60000.0 - amp * pulse);
}

struct Run { std::vector<unsigned long> stamps; std::vector<unsigned long> wall; };

// pattern: burst sizes cycle through `bursts`; if gapAt >= 0, the samples in [gapAt, gapAt+30) are held back and
// delivered in ONE call (queued case) or dropped (lostGap = true).
static Run feed(PPGFinger &f, const std::vector<int> &bursts, long total, long gapAt = -1, bool lostGap = false) {
  Run r; long k = 0; size_t bi = 0; unsigned long lastBeats = 0;
  while (k < total) {
    int n = bursts[bi++ % bursts.size()];
    if (gapAt >= 0 && k >= gapAt && k < gapAt + 30) {
      n = (int)(gapAt + 30 - k);
    }
    if (k + n > total) n = (int)(total - k);
    long red[64], ir[64];
    for (int i = 0; i < n; i++) { ir[i] = synthIR(k + i); red[i] = ir[i] * 9 / 10; }
    unsigned long nowMs = 5000UL + (unsigned long)(k + n - 1) * 10UL;       // the call happens when the newest sample is ready
    g_ms = nowMs;
    if (gapAt >= 0 && lostGap && k >= gapAt && k < gapAt + 30) {
      // samples lost in the gap: only the newest one survives
      f.ingestSamples(red + n - 1, ir + n - 1, 1, nowMs);
    } else {
      f.ingestSamples(red, ir, n, nowMs);
    }
    k += n;
    if (f.beatCount() != lastBeats) {
      lastBeats = f.beatCount();
      r.stamps.push_back(f.lastBeatTimeMs());
      r.wall.push_back(nowMs);
    }
    PPGFinger::RbvPair p; while (f.takeRBVSample(p)) {}
  }
  return r;
}

static void ibiStats(const Run &r, size_t skipFirst, double &minI, double &maxI, int &n, size_t skipAround = (size_t)-1, size_t skipCount = 0) {
  minI = 1e9; maxI = -1e9; n = 0;
  for (size_t i = skipFirst + 1; i < r.stamps.size(); i++) {
    if (skipAround != (size_t)-1 && i >= skipAround && i < skipAround + skipCount) continue;
    double d = (double)(r.stamps[i] - r.stamps[i - 1]);
    if (d < minI) minI = d;
    if (d > maxI) maxI = d;
    n++;
  }
}

static void test_sampleclock() {
  struct Case { const char *name; std::vector<int> bursts; } cases[] = {
    {"1 sample per call", {1}}, {"bursts of 4", {4}}, {"bursts of 8", {8}}, {"mixed 1,4,8,2,3", {1,4,8,2,3}},
  };
  for (auto &c : cases) {
    PPGFinger f; Run r = feed(f, c.bursts, 6000);        // 60 s
    double mn, mx; int n; ibiStats(r, 3, mn, mx, n);
    printf("sample clock, %-18s: %d beats, IBI min %.0f max %.0f ms\n", c.name, (int)r.stamps.size(), mn, mx);
    CHECK(r.stamps.size() >= 55, "%s: beats %zu", c.name, r.stamps.size());
    CHECK(mn >= 790 && mx <= 810, "%s: IBI range %.0f..%.0f", c.name, mn, mx);
    CHECK(f.rbvRingOverflows() == 0, "ring overflow");
  }
  // With breathing modulation the detector itself jitters by a couple of samples, so compare beat stamps
  // against the 1-sample-per-call run instead: bursts must not move any beat time.
  {
    g_mod = 0.15;
    PPGFinger f0; Run r0 = feed(f0, {1}, 6000);
    std::vector<int> pats[] = { {4}, {8}, {1,4,8,2,3} };
    for (auto &p : pats) {
      PPGFinger f1; Run r1 = feed(f1, p, 6000);
      size_t n = r0.stamps.size() < r1.stamps.size() ? r0.stamps.size() : r1.stamps.size();
      long worst = 0; for (size_t i = 0; i < n; i++) { long d = (long)r1.stamps[i] - (long)r0.stamps[i]; if (labs(d) > worst) worst = labs(d); }
      CHECK(r0.stamps.size() == r1.stamps.size() && worst <= 10, "burst stamps differ from continuous by %ld ms (beats %zu vs %zu)", worst, r0.stamps.size(), r1.stamps.size());
      printf("sample clock, modulated pulse, burst pattern starting %d: beat stamps differ from 1-per-call by at most %ld ms\n", p[0], worst);
    }
    g_mod = 0.0;
  }
  // 300 ms stall with the samples queued (sensor FIFO kept them): delivered in one call, no resync needed, IBIs stay exact
  {
    PPGFinger f; Run r = feed(f, {1}, 6000, 3000, false);
    double mn, mx; int n; ibiStats(r, 3, mn, mx, n);
    printf("sample clock, 300 ms stall queued : IBI min %.0f max %.0f ms\n", mn, mx);
    CHECK(mn >= 790 && mx <= 810, "queued gap: IBI %.0f..%.0f", mn, mx);
  }
  // 300 ms of samples LOST: the clock re-syncs to millis(); only the beat across the gap may be off, stamps realign after
  {
    PPGFinger f; Run r = feed(f, {1}, 6000, 3000, true);
    size_t after = 0; for (size_t i = 0; i < r.wall.size(); i++) if (r.wall[i] >= 5000UL + 3030UL * 10UL) { after = i; break; }
    double mn, mx; int n; ibiStats(r, 3, mn, mx, n, after - 1, 3);
    printf("sample clock, 300 ms stall lost   : IBI (excluding the 2 beats around the gap) min %.0f max %.0f ms\n", mn, mx);
    CHECK(mn >= 790 && mx <= 810, "lost gap: IBI %.0f..%.0f", mn, mx);
    // stamps follow wall time again: offset (wall - stamp) before and after the gap agree within 20 ms
    double off0 = (double)r.wall[10] - (double)r.stamps[10];
    double offN = (double)r.wall.back() - (double)r.stamps.back();
    CHECK(fabs(off0 - offN) <= 20.0, "clock re-sync: offset %.0f vs %.0f", off0, offN);
    printf("sample clock re-sync              : wall-stamp offset %.0f ms before, %.0f ms after the gap\n", off0, offN);
  }
  // sensor clock 1% slow (99 sps real): the 200 ms resync must not be needed every few seconds
  {
    PPGFinger f; long k = 0; unsigned long lastB = 0; std::vector<unsigned long> st;
    for (long j = 0; j < 12000; j++) {            // 120 s of sensor time
      double realMs = 5000.0 + j * 10.1;           // sensor delivers 1% slower than 100 sps
      unsigned long nowMs = (unsigned long)realMs; g_ms = nowMs;
      long ir = synthIR(k), red = ir; k++;
      f.ingestSamples(&red, &ir, 1, nowMs);
      PPGFinger::RbvPair p; while (f.takeRBVSample(p)) {}
      if (f.beatCount() != lastB) { lastB = f.beatCount(); st.push_back(f.lastBeatTimeMs()); }
    }
    double mn = 1e9, mx = -1e9; for (size_t i = 4; i < st.size(); i++) { double d = (double)(st[i] - st[i-1]); if (d < mn) mn = d; if (d > mx) mx = d; }
    printf("sample clock, sensor 1%% slow      : IBI min %.0f max %.0f ms (true IBI 808 ms)\n", mn, mx);
    CHECK(mn >= 795 && mx <= 825, "slow sensor clock: IBI %.0f..%.0f (no resync jumps)", mn, mx);
  }
  // RBV ring hands over every pair with its stamp, in order
  {
    PPGFinger f; long red[8], ir[8];
    for (int i = 0; i < 8; i++) { ir[i] = 60000 + i; red[i] = 50000 + i; }
    g_ms = 10000; f.ingestSamples(red, ir, 8, 10000);
    PPGFinger::RbvPair p; int n = 0; unsigned long prevT = 0; bool ordered = true;
    while (f.takeRBVSample(p)) { if (n && p.t != prevT + 10) ordered = false; CHECK(p.ir == 60000 + n && p.red == 50000 + n, "pair content"); prevT = p.t; n++; }
    CHECK(n == 8 && ordered, "ring: %d pairs, ordered=%d", n, (int)ordered);
    CHECK(prevT == 10000, "newest stamp == nowMs (%lu)", prevT);
  }
  printf("sample clock: checked\n");
}

// ------------------------------------------------------------------ SDNN over a 5 min window
static void test_hrv_window() {
  HrvWindow h; h.reset();
  const unsigned long W = HRV_WINDOW_MS;
  unsigned long t = 1000;
  // alternating 770 / 830 ms: mean 800, SD about 30
  auto feed = [&](unsigned long upTo) { static int k = 0; while (t < upTo) { float ibi = (k++ & 1) ? 830.0f : 770.0f; t += (unsigned long)ibi; h.push(t, ibi); } };
  feed(1000 + 60000UL); h.update(t, W, HRV_MIN_COVER);
  CHECK(!h.valid, "1 min of data is not a valid 5 min recording");
  CHECK(h.cover > 0.15f && h.cover < 0.25f, "cover after 1 min ~0.2 (%.2f)", h.cover);
  feed(1000 + W - 5000UL); h.update(t, W, HRV_MIN_COVER);
  CHECK(!h.valid, "4m55s: still not valid");
  feed(1000 + W + 2000UL); h.update(t, W, HRV_MIN_COVER);
  CHECK(h.valid, "5 min: valid (cover %.2f)", h.cover);
  CHECK(fabsf(h.sdnn - 30.0f) < 1.5f, "SDNN ~30 (%.2f)", h.sdnn);
  printf("HRV: 1 min not valid, 5 min valid, SDNN=%.1f cover=%.2f\n", h.sdnn, h.cover);
  // a gap (PVi/SDNN off for 2 min) lowers cover below 80%: invalid
  unsigned long now = t + 120000UL; h.update(now, W, HRV_MIN_COVER);
  CHECK(!h.valid, "2 min gap: cover %.2f < 0.80 -> invalid", h.cover);
  // dropSince removes the last 90 s
  HrvWindow g = h; g.dropSince(t - 90000UL);
  CHECK(g.n < h.n && !g.valid, "dropSince removes recent intervals (%u -> %u)", h.n, g.n);
  // window longer than the ring cannot overflow it
  HrvWindow r; r.reset(); unsigned long u = 1; for (int i = 0; i < 3000; i++) { u += 300; r.push(u, 300.0f); }
  r.update(u, W, HRV_MIN_COVER); CHECK(r.n == HRV_MAX_N, "ring capped at %d", HRV_MAX_N);
  printf("HRV window: checked\n");
}

// ------------------------------------------------------------------ PVi reference, tracking, L2
static void test_pvi_tracker() {
  PviTracker p; p.reset();
  unsigned long t = 10000;
  auto sec = [&](bool valid, float v, bool due) { t += 1000; p.tick(t, valid, v, due); };
  // reference: median of the first 120 valid values (outliers do not matter), invalid seconds are skipped
  for (int i = 0; i < 119; i++) sec(i % 5 != 0, (i % 17 == 0) ? 60.0f : 40.0f, false);
  for (int i = 0; i < 40 && !p.refSet; i++) sec(true, 40.0f, false);
  CHECK(p.refSet && fabsf(p.ref - 40.0f) < 0.01f, "reference = median of the first values (%.2f)", p.ref);
  CHECK(!p.l2On, "no L2 before due");
  float refv = p.ref;
  for (int i = 0; i < 400; i++) sec(true, 60.0f, false);        // PVi rises 50% but not due yet
  CHECK(p.dValid() && p.dPct() > 40.0f && !p.l2On, "dPVi %.1f%% but L2 waits for due", p.dPct());
  CHECK(p.ref == refv, "reference does not move");
  sec(true, 60.0f, true);
  CHECK(p.l2On, "L2 on once due and d > 23.53");
  // hysteresis: back to +20% stays on, +15% turns off
  for (int i = 0; i < 330; i++) sec(true, 48.0f, true);
  CHECK(p.dPct() > 18.5f && p.dPct() < 23.5f && p.l2On, "d=%.1f%% inside the hysteresis band: stays on", p.dPct());
  for (int i = 0; i < 330; i++) sec(true, 46.0f, true);
  CHECK(!p.l2On, "d=%.1f%% below 18.53: L2 off", p.dPct());
  // invalid seconds change nothing
  for (int i = 0; i < 330; i++) sec(true, 60.0f, true);
  CHECK(p.l2On, "on again");
  for (int i = 0; i < 100; i++) sec(false, 0.0f, true);
  CHECK(p.l2On, "invalid seconds do not clear L2");
  // after 5 min of nothing valid the tracking value is gone
  for (int i = 0; i < 400; i++) sec(false, 0.0f, true);
  CHECK(!p.trackOk && !p.dValid(), "no valid values for 5 min: tracking value invalid");
  // dropSince before the reference is set removes the recent values
  PviTracker q; q.reset(); t = 10000;
  for (int i = 0; i < 100; i++) { t += 1000; q.tick(t, true, 40.0f, false); }
  q.dropSince(t - 30000UL);
  CHECK(q.refN <= 71 && q.refN >= 69, "dropSince removes 30 s of reference candidates (%u left)", q.refN);
  // restore
  PviTracker r; r.restore(true, 42.0f, true);
  CHECK(r.refSet && r.l2On && r.ref == 42.0f && !r.trackOk, "restore: reference and L2 back, tracking restarts");
  PviTracker r0; r0.restore(false, 0.0f, true);
  CHECK(!r0.refSet && !r0.l2On, "restore without reference: L2 off");
  printf("PVi tracker: checked\n");
}

// ------------------------------------------------------------------ PVi / SDNN gating in PPGFinger
static void test_gating() {
  PPGFinger f; long k = 0; unsigned long nowMs = 5000;
  g_mod = 0.25;
  auto run = [&](long samples) {
    for (long j = 0; j < samples; j++, k++) {
      nowMs = 5000UL + (unsigned long)k * 10UL; g_ms = nowMs;
      long ir = synthIR(k), red = ir;
      f.ingestSamples(&red, &ir, 1, nowMs);
      PPGFinger::RbvPair p; while (f.takeRBVSample(p)) {}
    }
  };
  run(HRV_WINDOW_MS / 10 - 3000);                    // 4m30
  CHECK(!f.hrvValid(), "4m30: SDNN not valid yet");
  run(5000);                                          // 5m20
  CHECK(f.hrvValid(), "5m20: SDNN valid (cover %.2f, SDNN %.1f)", f.hrvCover(), f.hrvSDNN());
  CHECK(f.pviValid(nowMs), "PVi valid (%.1f)", f.currentPVi());
  float s0 = f.hrvSDNN();
  // warning shows: gate closes, last 90 s dropped, nothing new collected
  f.setQualityGate(false); f.dropRecent(nowMs - GATE_BACKOUT_MS);
  run(100);
  CHECK(!f.hrvValid() && !f.pviValid(nowMs) && f.currentPVi() == 0.0f, "gate closed: SDNN and PVi invalid");
  run(3000);
  CHECK(!f.hrvValid() && !f.pviValid(nowMs), "30 s later still off");
  // gate opens: collection restarts; SDNN needs cover again
  f.setQualityGate(true); run(6000);
  CHECK(!f.hrvValid(), "after re-opening: SDNN not valid until the window refills (cover %.2f)", f.hrvCover());
  run(HRV_WINDOW_MS / 10);
  CHECK(f.hrvValid() && f.pviValid(nowMs), "5 min after re-opening: both valid again (SDNN %.1f, was %.1f)", f.hrvSDNN(), s0);
  // baseline flag: PI only when SDNN is not usable
  f.captureBaselineFlag(false);
  CHECK(f.baselineCaptured() && f.baselineSdnnOk() == false, "flag captured, SDNN not used");
  printf("gating: checked\n");
}

// ------------------------------------------------------------------ L3 pulse size
// Beats arrive once a second with AC = 100 * level. t0 = tracker start.
static void test_pulse_size() {
  struct Rig {
    PulseSizeTracker p; unsigned long t0 = 1000, t = 1000; bool highRisk = false;
    Rig() { p.start(t0); }
    // advance sec seconds at the given level, one beat a second, tick every second
    void run(unsigned sec, double level, double gapFrac = 0.0) {
      for (unsigned i = 0; i < sec; i++) { t += 1000; if ((double)(i % 100) / 100.0 >= gapFrac) p.addBeat(t, (float)(100.0 * level)); p.tick(t, highRisk); }
    }
    double min() const { return (t - t0) / 60000.0; }
  };
  { // reference locks at T0 + 5 min; no L3 before about T0 + 8 min; a steady pulse never fires
    Rig r;
    r.run(299, 1.0); CHECK(!r.p.refSet, "ref not locked before 5 min");
    r.run(2, 1.0);   CHECK(r.p.refSet && fabsf(r.p.ref - 100.0f) < 0.5f, "ref locked at T0+5 min (%.1f)", r.p.ref);
    r.run(600, 1.0); CHECK(!r.p.on && r.p.mOk && fabsf(r.p.m - 1.0f) < 0.01f, "steady pulse: m=%.2f, no L3 after 15 min", r.p.m);
    Rig q; q.run(301, 1.0); q.run(60, 0.5);
    CHECK(!q.p.mOk && !q.p.on, "1 min after the lock: window not valid, no L3");
  }
  { // step fall to 0.5 at T0 + 5 min: L3 about 2.5 min later (first possible about T0 + 7.5 min)
    Rig r; r.run(301, 1.0); unsigned s = 0;
    while (!r.p.on && s < 600) { r.run(1, 0.5); s++; }
    CHECK(r.p.on && s >= 140 && s <= 200, "step to 0.5: L3 after %u s (m=%.2f)", s, r.p.m);
    printf("pulse size: step fall to 0.5 -> L3 %.1f s later, at T0+%.1f min\n", (double)s, r.min());
  }
  { // 0.65 threshold with L1: m = 0.62 fires only with L1
    Rig a, b; b.highRisk = true;
    a.run(301, 1.0); b.run(301, 1.0); a.run(600, 0.62); b.run(600, 0.62);
    CHECK(!a.p.on && b.p.on, "m=0.62: off at 0.60, on with L1 (0.65)");
  }
  { // hysteresis: off only after m > 0.70 for the sustain time
    Rig r; r.run(301, 1.0); r.run(400, 0.4); CHECK(r.p.on, "on");
    r.run(400, 0.68); CHECK(r.p.on, "m=%.2f between 0.65 and 0.70: stays on", r.p.m);
    Rig s; s.run(301, 1.0); s.run(400, 0.4);
    while (s.p.m <= PS_OFF) s.run(10, 0.9);
    CHECK(s.p.on, "m just above 0.70: still on (sustain not yet over)");
    unsigned long above = s.t; while (s.p.on && s.t - above < 400000UL) s.run(10, 0.9);
    CHECK(!s.p.on && s.t - above >= PS_OFF_SUSTAIN_MS - 10000UL, "off after %.0f s above 0.70", (s.t - above) / 1000.0);
    Rig d; d.run(301, 1.0); d.run(400, 0.4);
    for (int i = 0; i < 20; i++) { d.run(60, 0.95); d.run(60, 0.40); }
    CHECK(d.p.on, "m bouncing across 0.70 never holds long enough: stays on");
  }
  { // coverage below 50% gives no decision, and the state is kept
    Rig r; r.run(301, 1.0); r.run(400, 0.4); CHECK(r.p.on && r.p.mOk, "on, window valid");
    for (int i = 0; i < 400; i++) { r.t += 1000; r.p.tick(r.t, false); }      // no beats at all
    CHECK(!r.p.mOk && r.p.on, "no beats: window invalid, L3 state kept");
    Rig c; c.run(301, 1.0);
    for (unsigned i = 0; i < 400; i++) { c.t += 1000; if (i % 5 == 0) c.p.addBeat(c.t, 30.0f); c.p.tick(c.t, false); }
    CHECK(!c.p.mOk && !c.p.on, "beats cover 40%% of the window (gaps cap at 2 s): no decision");
  }
  { // cap at 1: a few big beats do not lift m
    Rig r; r.run(301, 1.0); r.run(200, 0.4);
    for (int i = 0; i < 100; i++) { r.t += 1000; r.p.addBeat(r.t, 900.0f); r.p.tick(r.t, false); }   // 9x the reference
    CHECK(r.p.xV[(r.p.head + PS_BEAT_MAX - 1) % PS_BEAT_MAX] == 1.0f, "x_b capped at 1");
    r.run(150, 0.4); CHECK(r.p.on, "large beats capped: still on (m=%.2f)", r.p.m);
  }
  { // snapshot: reference, L3 state and history survive; a new T0 and a new session reset them
    Rig r; r.run(301, 1.0); r.run(500, 0.4);
    uint8_t bx[PS_SNAP_BINS], bn[PS_SNAP_BINS]; uint16_t bc[PS_SNAP_BINS];
    r.p.saveBins(r.t, bx, bn, bc);
    PulseSizeTracker q; q.restore(r.p.refSet, r.p.ref, r.p.on, bx, bn, bc, 77000UL);
    CHECK(q.refSet && q.ref == r.p.ref && q.on && q.started, "restore: AC_ref and L3 state kept");
    q.lastEvalMs = 0; q.tick(77000UL + 10000UL, false);
    CHECK(q.mOk && fabsf(q.m - r.p.m) < 0.03f, "restore: history gives m=%.2f (was %.2f)", q.m, r.p.m);
    PulseSizeTracker n0; n0.restore(false, 0.0f, true, bx, bn, bc, 5000UL);
    CHECK(!n0.started && !n0.on, "restore without a reference does nothing");
    r.p.start(r.t); CHECK(!r.p.refSet && !r.p.on && r.p.n == 0, "new T0 clears the reference and history");
    r.p.sim = 0.25f; r.p.reset(); CHECK(!r.p.started && r.p.n == 0 && !r.p.on, "reset clears everything");
  }
  { // simulate command: sim = 0.5 on new beats gives L3 about 2.5 min later
    Rig r; r.run(301, 1.0); r.run(120, 1.0);
    r.p.sim *= 0.5f; unsigned s = 0; while (!r.p.on && s < 600) { r.run(1, 1.0); s++; }
    CHECK(r.p.on && s >= 100 && s <= 200, "sim x0.5 (120 s of normal beats before): L3 after %u s", s);
    r.p.sim = 1.0f; r.run(500, 1.0);
    // valid pulse windows: signal ok while beats flow, not after 2 min without
    CHECK(r.p.signalOk(r.t), "valid pulse window seen just now");
    for (int i = 0; i < 120; i++) { r.t += 1000; r.p.tick(r.t, false); }
    CHECK(!r.p.signalOk(r.t), "no beats for 2 min: no valid pulse window");
  }
  { // PPGFinger hands over the AC of kept beats
    PPGFinger f; long k = 0; unsigned long nowMs = 5000; g_mod = 0.0;
    int n = 0; float sum = 0; unsigned long t; float ac;
    for (long j = 0; j < 4000; j++, k++) {
      nowMs = 5000UL + (unsigned long)k * 10UL; g_ms = nowMs;
      long ir = synthIR(k), red = ir; f.ingestSamples(&red, &ir, 1, nowMs);
      PPGFinger::RbvPair p; while (f.takeRBVSample(p)) {}
      while (f.takeBeatAC(t, ac)) { n++; sum += ac; }
    }
    CHECK(n > 20 && sum / n > 5.0f, "kept beats reach the AC queue (%d beats, mean AC %.1f)", n, n ? sum / n : 0.0f);
  }
  printf("pulse size: checked\n");
}

// ------------------------------------------------------------------ NO PULSE
static void test_nopulse() {
  NoPulseTracker t; t.reset();
  // fresh contact: amplitude starts at the 3.0 floor -> fault only after 10 s
  bool any = false;
  for (unsigned long ms = 0; ms <= OCCLUSION_CHECK_MS; ms += 100) any |= t.update(true, 3.0f, 1000 + ms);
  CHECK(!any, "fresh contact faulted before 10 s");
  CHECK(t.update(true, 3.0f, 1000 + OCCLUSION_CHECK_MS + 100), "fresh contact, no pulse 10 s -> fault");
  // bench case: finger on for minutes, good pulse, then a stall reset drops amp to 3.0 for 2 s
  t.reset();
  for (unsigned long ms = 0; ms < 300000; ms += 100) t.update(true, 900.0f, ms);
  bool fired = false;
  for (unsigned long ms = 300000; ms < 302000; ms += 100) fired |= t.update(true, 3.0f, ms);
  for (unsigned long ms = 302000; ms < 320000; ms += 100) fired |= t.update(true, 400.0f, ms);
  CHECK(!fired, "2 s amplitude dip after a long good contact raised NO PULSE");
  // ... but a real 12 s loss of pulse still faults
  t.reset();
  for (unsigned long ms = 0; ms < 300000; ms += 100) t.update(true, 900.0f, ms);
  bool late = false; unsigned long at = 0;
  for (unsigned long ms = 300000; ms < 312000; ms += 100) if (t.update(true, 3.0f, ms) && !late) { late = true; at = ms; }
  CHECK(late && at > 300000 + OCCLUSION_CHECK_MS - 100, "real loss: fault after 10 s (at %lu)", at - 300000);
  // finger off clears it
  CHECK(!t.update(false, 3.0f, 313000), "finger off clears");
  printf("no pulse: fresh contact 10 s, 2 s dip after long contact -> no fault, real 12 s loss -> fault after %lu ms\n", at - 300000);
  // relative floor: noise-sized "beats" (amp 28 at a light level of 70000 = 0.04%) count as no pulse
  t.reset(); bool rel = false;
  for (unsigned long ms = 0; ms <= OCCLUSION_CHECK_MS + 200; ms += 100) rel = t.update(true, 28.0f, ms, 70000.0f);
  CHECK(rel, "noise-sized amplitude (0.04%%) not treated as no pulse");
  t.reset(); rel = false;
  for (unsigned long ms = 0; ms <= OCCLUSION_CHECK_MS + 200; ms += 100) rel |= t.update(true, 315.0f, ms, 70000.0f);
  CHECK(!rel, "PI 0.45 (lowest bench value) treated as no pulse");
}


// Raw IR after contact at tc (s). Level: 500 before contact; 0.3 s landing ramp from
// 35k to 67k; then creeps toward 72k with time constant creepTau (s). Pulse: dip of
// 1% of the level at bpm. Optional step (finger shift) of stepFrac at tStep.
struct Contact {
  double tc = 2.0, creepTau = 4.0, bpm = 72.0, stepAt = -1.0, stepFrac = 0.0, noise = 30.0, pulseFrac = 0.01;
  double jitterUntil = -1.0;   // finger fidgeting: +-6% light jumps every 0.5 s until this time after contact
  double level(double t) const {
    if (t < tc) return 500.0;
    double s = t - tc;
    double lv = s < 0.3 ? 35000.0 + (67000.0 - 35000.0) * s / 0.3 : 67000.0 + 5000.0 * (1.0 - exp(-(s - 0.3) / creepTau));
    if (stepAt >= 0 && t >= stepAt) lv *= 1.0 + stepFrac;
    if (s < jitterUntil) lv *= ((long)(s / 0.5) & 1) ? 1.06 : 0.94;
    return lv;
  }
};

struct Result {
  double firstBeat = -1, firstBpm = -1, firstValid = -1, noPulseAt = -1, blankedS = 0, lastBlankEnd = -1;
};

// Runs 40 s. imuFrom/imuTo: accelerometer says moving (s), like loop() does.
static Result runContact(const Contact &c, double imuFrom = -1, double imuTo = -1, double total = 40.0) {
  PPGFinger f; NoPulseTracker np; np.reset();
  std::mt19937 rng(7); std::normal_distribution<double> n(0.0, c.noise);
  Result r; bool wasBlank = false;
  for (long k = 0; k * 0.01 < total; k++) {
    double t = k * 0.01;
    unsigned long now = 1000UL + (unsigned long)k * 10UL; g_ms = now;
    if (imuFrom >= 0 && t >= imuFrom && t < imuTo && k % 2 == 0) f.setExternalMotionUntil(now + 2000UL);
    double lv = c.level(t);
    double ph = fmod((t - c.tc) * c.bpm / 60.0, 1.0); if (ph < 0) ph += 1.0;
    double pulse = t >= c.tc ? c.pulseFrac * lv * 0.5 * (1.0 - cos(2.0 * M_PI * ph)) : 0.0;
    long ir = (long)(lv - pulse + n(rng)), red = ir * 9 / 10;
    unsigned long beatsBefore = f.beatCount();
    f.ingestSamples(&red, &ir, 1, now);
    PPGFinger::RbvPair p; while (f.takeRBVSample(p)) {}
    bool fp = f.fingerPresent();
    // same call as idh_bracelet.ino loop()
    bool npf = np.update(fp && f.pulseCheckActive(), f.typicalAmp(), now, f.dcBaseline());
    double rel = t - c.tc;
    if (f.beatCount() != beatsBefore && r.firstBeat < 0) r.firstBeat = rel;
    if (f.bpm() >= 1.0f && r.firstBpm < 0) r.firstBpm = rel;
    if (f.validBeats() > 0 && r.firstValid < 0) r.firstValid = rel;
    if (npf && r.noPulseAt < 0) r.noPulseAt = rel;
    bool bl = fp && f.motionBlanked();
    if (bl) r.blankedS += 0.01;
    if (wasBlank && !bl) r.lastBlankEnd = rel;
    wasBlank = bl;
  }
  return r;
}

static void test_contact_settle() {
  {   // the bench case: finger lands, IR creeps 67k -> 72k, hand still
    Contact c;
    Result r = runContact(c);
    printf("contact, IR creep (tau 4 s), hand still: blanked %.1f s, first beat %.1f s, BPM at %.1f s, PI/HRV at %.1f s, NO PULSE %s\n",
           r.blankedS, r.firstBeat, r.firstBpm, r.firstValid, r.noPulseAt < 0 ? "never" : "FIRED");
    CHECK(r.blankedS < 0.05, "blanked %.1f s while the hand was still", r.blankedS);
    CHECK(r.firstBeat >= 0 && r.firstBeat < 3.0, "first beat at %.1f s", r.firstBeat);
    CHECK(r.firstBpm >= 0 && r.firstBpm < 5.0, "BPM at %.1f s", r.firstBpm);
    CHECK(r.firstValid >= 0 && r.firstValid < 15.0, "PI/HRV at %.1f s", r.firstValid);
    CHECK(r.noPulseAt < 0, "NO PULSE at %.1f s with a good pulse", r.noPulseAt);
  }
  {   // slower creep (tau 8 s, still 5k): same expectations
    Contact c; c.creepTau = 8.0;
    Result r = runContact(c);
    printf("contact, IR creep (tau 8 s), hand still: blanked %.1f s, BPM at %.1f s, NO PULSE %s\n",
           r.blankedS, r.firstBpm, r.noPulseAt < 0 ? "never" : "FIRED");
    CHECK(r.blankedS < 0.05, "slow creep: blanked %.1f s", r.blankedS);
    CHECK(r.firstBpm >= 0 && r.firstBpm < 5.0, "slow creep: BPM at %.1f s", r.firstBpm);
    CHECK(r.noPulseAt < 0, "slow creep: NO PULSE");
  }
  {   // hand moves 1-3 s after contact (accelerometer): blanked, then recovers, no NO PULSE
    Contact c;
    Result r = runContact(c, c.tc + 1.0, c.tc + 3.0);
    printf("contact + hand moving 1-3 s after: blanked %.1f s, blanking ended %.1f s, BPM at %.1f s, NO PULSE %s\n",
           r.blankedS, r.lastBlankEnd, r.firstBpm, r.noPulseAt < 0 ? "never" : "FIRED");
    CHECK(r.blankedS > 3.0, "movement during settle not blanked (%.1f s)", r.blankedS);
    CHECK(r.firstBpm >= 0 && r.firstBpm < 14.0, "BPM after early movement at %.1f s", r.firstBpm);
    CHECK(r.noPulseAt < 0, "NO PULSE after early movement");
  }
  {   // real occlusion: steady contact, no pulse at all -> NO PULSE still fires, 10 s after settling
    Contact c; c.pulseFrac = 0.0;
    Result r = runContact(c);
    printf("contact, no pulse at all: NO PULSE at %.1f s after contact\n", r.noPulseAt);
    CHECK(r.noPulseAt > (CONTACT_SETTLE_MS + OCCLUSION_CHECK_MS) / 1000.0 - 0.2 && r.noPulseAt < 16.0, "NO PULSE at %.1f s", r.noPulseAt);
  }
  {   // finger fidgeting in the clip for 12 s, no accelerometer: settling is capped, then the
      // light-based trigger blanks the rest; BPM once it stops
    Contact c; c.jitterUntil = 12.0;
    Result r = runContact(c);
    printf("finger fidgeting 12 s, IMU quiet: blanked %.1f s, blanking ended %.1f s, BPM at %.1f s, NO PULSE %s\n",
           r.blankedS, r.lastBlankEnd, r.firstBpm, r.noPulseAt < 0 ? "never" : "FIRED");
    CHECK(r.blankedS > 1.0, "fidgeting after the settle cap not blanked (%.1f s)", r.blankedS);
    CHECK(r.firstBpm > 12.0 && r.firstBpm < 22.0, "fidgeting: BPM at %.1f s", r.firstBpm);
    CHECK(r.noPulseAt < 0, "fidgeting: NO PULSE");
  }
  {   // finger shifts in the clip (light level +8% step) 15 s after contact, accelerometer quiet:
      // light-based trigger must still catch it, and blanking must end ~MOTION_BLANK_MS later
      // instead of re-firing while the slow DC average catches up with the new level.
    Contact c; c.stepAt = c.tc + 15.0; c.stepFrac = 0.08;
    Result r = runContact(c);
    double blankLen = r.lastBlankEnd - 15.0;
    printf("finger shift (+8%% light) at 15 s, IMU quiet: blanked %.1f s in total, ended %.1f s after the shift\n", r.blankedS, blankLen);
    CHECK(r.blankedS > 5.0, "finger shift not blanked (%.1f s)", r.blankedS);
    CHECK(blankLen > 5.5 && blankLen < 7.5, "blanking after the shift lasted %.1f s (expected ~%lu s)", blankLen, MOTION_BLANK_MS / 1000UL);
    CHECK(r.noPulseAt < 0, "NO PULSE after finger shift");
  }
}

// Bpm shown during the warm-up must be right and must not survive bad intervals.
static void test_warmup_bpm() {
  Contact c; c.bpm = 60.0;
  Result r = runContact(c);
  CHECK(r.firstBpm >= 0 && r.firstBpm < 5.0, "60 bpm: BPM at %.1f s", r.firstBpm);
  // read the value at the end of the warm-up and after
  PPGFinger f;
  std::mt19937 rng(3); std::normal_distribution<double> n(0.0, 30.0);
  float bpmAt5 = 0, bpmAt30 = 0;
  for (long k = 0; k < 3000; k++) {
    double t = k * 0.01; unsigned long now = 1000UL + (unsigned long)k * 10UL; g_ms = now;
    double lv = c.level(t + c.tc), ph = fmod(t * 60.0 / 60.0, 1.0);
    long ir = (long)(lv - 0.01 * lv * 0.5 * (1.0 - cos(2.0 * M_PI * ph)) + n(rng)), red = ir;
    f.ingestSamples(&red, &ir, 1, now);
    PPGFinger::RbvPair p; while (f.takeRBVSample(p)) {}
    if (k == 700) bpmAt5 = f.bpm();
  }
  bpmAt30 = f.bpm();
  printf("warm-up BPM: 60 bpm pulse -> %.1f at 7 s (warm-up), %.1f at 30 s\n", bpmAt5, bpmAt30);
  CHECK(fabsf(bpmAt5 - 60.0f) < 3.0f, "warm-up BPM %.1f", bpmAt5);
  CHECK(fabsf(bpmAt30 - 60.0f) < 3.0f, "BPM after warm-up %.1f", bpmAt30);
}


static const float DEG = (float)M_PI / 180.0f;

// Gravity for a hand tilted by angle (rad) about the x axis, starting from (0, 0.6, 0.8) g.
static void grav(float ang, float &x, float &y, float &z) {
  float y0 = 0.6f, z0 = 0.8f;
  x = 0.0f; y = y0 * cosf(ang) - z0 * sinf(ang); z = y0 * sinf(ang) + z0 * cosf(ang);
}

// Runs the detector over [t0, t1) ms at 50 Hz; returns how many samples reported "moving".
template <typename F>
static int runImu(ImuMotion &m, unsigned long t0, unsigned long t1, F sample, std::mt19937 &rng, float noiseMg = 2.0f) {
  std::normal_distribution<float> n(0.0f, noiseMg / 1000.0f);
  int mov = 0;
  for (unsigned long t = t0; t < t1; t += IMU_READ_MS) {
    float x, y, z; sample(t, x, y, z);
    m.update(x + n(rng), y + n(rng), z + n(rng), t, IMU_MOTION_MG, IMU_TAU_MS);
    if (m.moving(t, IMU_HOLD_MS)) mov++;
  }
  return mov;
}

static void test_detector() {
  std::mt19937 rng(1);
  {   // still, any orientation, sensor noise: never moving
    ImuMotion m; m.reset();
    int mov = runImu(m, 0, 60000, [](unsigned long, float &x, float &y, float &z) { grav(0.3f, x, y, z); }, rng);
    CHECK(mov == 0, "still hand flagged moving %d times", mov);
    printf("detector: still hand, noise 2 mg/axis -> moving 0 of 3000 samples\n");
  }
  {   // slow posture creep: 20 deg over 60 s -> not moving
    ImuMotion m; m.reset();
    int mov = runImu(m, 0, 60000, [](unsigned long t, float &x, float &y, float &z) { grav(20.0f * DEG * t / 60000.0f, x, y, z); }, rng);
    CHECK(mov == 0, "slow creep flagged moving %d times", mov);
  }
  {   // wrist turn 30 deg in 0.5 s at t = 10 s, no linear acceleration: moving, then clears
    ImuMotion m; m.reset();
    auto turn = [](unsigned long t, float &x, float &y, float &z) {
      float a = t < 10000 ? 0.0f : (t < 10500 ? 30.0f * DEG * (t - 10000) / 500.0f : 30.0f * DEG);
      grav(a, x, y, z);
    };
    runImu(m, 0, 10000, turn, rng);
    CHECK(!m.moving(9999, IMU_HOLD_MS), "not moving before the turn");
    int mov = runImu(m, 10000, 10600, turn, rng);
    CHECK(mov > 0, "turn not detected");
    runImu(m, 10600, 16000, turn, rng);
    CHECK(!m.moving(15999, IMU_HOLD_MS), "still moving 5.4 s after the turn ended");
    // find when it cleared
    ImuMotion m2; m2.reset(); unsigned long clearAt = 0; bool was = false;
    std::mt19937 r2(2);
    std::normal_distribution<float> n(0.0f, 0.002f);
    for (unsigned long t = 0; t < 20000; t += IMU_READ_MS) {
      float x, y, z; turn(t, x, y, z);
      m2.update(x + n(r2), y + n(r2), z + n(r2), t, IMU_MOTION_MG, IMU_TAU_MS);
      bool mv = m2.moving(t, IMU_HOLD_MS);
      if (was && !mv && t > 10000) { clearAt = t; break; }
      was = mv;
    }
    printf("detector: 30 deg wrist turn in 0.5 s -> moving; flag clears %.1f s after the turn ends\n", (clearAt - 10500) / 1000.0);
  }
  // shakes at 2 Hz along x: small movement allowed, rough movement (1 s average > IMU_MOTION_MG) flagged
  auto shake = [&](float peakG) {
    ImuMotion m; m.reset();
    runImu(m, 0, 5000, [](unsigned long, float &x, float &y, float &z) { grav(0, x, y, z); }, rng);
    return runImu(m, 5000, 10000, [peakG](unsigned long t, float &x, float &y, float &z) {
      grav(0, x, y, z); x += peakG * sinf(2.0f * (float)M_PI * 2.0f * t / 1000.0f); }, rng);
  };
  {   // 100 mg peak (about 64 mg average): small, allowed
    int mov = shake(0.10f);
    CHECK(mov == 0, "100 mg shake flagged rough %d times", mov);
    printf("detector: 100 mg 2 Hz shake (small) -> rough in %d of 250 samples\n", mov);
  }
  {   // 130 mg peak (about 83 mg average): still below 98 mg, allowed
    int mov = shake(0.13f);
    CHECK(mov == 0, "130 mg shake flagged rough %d times", mov);
  }
  {   // 200 mg peak (about 127 mg average): rough
    int mov = shake(0.20f);
    CHECK(mov > 200, "200 mg shake mostly rough (%d of 250)", mov);
    printf("detector: 200 mg 2 Hz shake (rough) -> rough in %d of 250 samples\n", mov);
  }
  {   // 500 mg peak: rough
    int mov = shake(0.50f);
    CHECK(mov > 230, "500 mg shake mostly rough (%d of 250)", mov);
  }
  {   // 15 mg 2 Hz wobble (well under threshold): not moving
    ImuMotion m; m.reset();
    int mov = runImu(m, 0, 10000, [](unsigned long t, float &x, float &y, float &z) {
      grav(0, x, y, z); x += 0.015f * sinf(2.0f * (float)M_PI * 2.0f * t / 1000.0f); }, rng);
    CHECK(mov == 0, "15 mg wobble flagged moving %d times", mov);
  }
  {   // long gap between reads (I2C hiccup), same orientation: no false trigger
    ImuMotion m; m.reset();
    runImu(m, 0, 5000, [](unsigned long, float &x, float &y, float &z) { grav(0.2f, x, y, z); }, rng);
    float x, y, z; grav(0.2f, x, y, z);
    m.update(x, y, z, 8000, IMU_MOTION_MG, IMU_TAU_MS);
    CHECK(!m.moving(8000, IMU_HOLD_MS), "gap caused a false trigger");
  }
}

// ---------------------------------------------------------------- PPG integration
static long synthIR75(long k) {
  double t = k * 0.01;
  double ph = fmod(t * 75.0 / 60.0, 1.0);
  double pulse = 0.5 * (1.0 - cos(2.0 * M_PI * ph));
  return (long)(60000.0 - 900.0 * pulse);
}

struct Seg { unsigned long from, to; };

// Feeds a clean 75 bpm pulse for totalMs; during each IMU segment, calls
// setExternalMotionUntil(now + IMU_HOLD_MS) every 20 ms like loop() does.
// Returns beat times; counts RBV pairs marked ok inside the blanked spans.
static std::vector<unsigned long> feedPpg(PPGFinger &f, unsigned long totalMs, const std::vector<Seg> &imu, int &okInBlank, int &cleanInBlank) {
  std::vector<unsigned long> beats; unsigned long lastBeats = 0;
  okInBlank = 0; cleanInBlank = 0;
  for (long k = 0; k * 10UL < totalMs; k++) {
    unsigned long now = 5000UL + k * 10UL;
    g_ms = now;
    unsigned long rel = k * 10UL;
    bool inImu = false, inBlank = false;
    for (auto &s : imu) {
      if (rel >= s.from && rel < s.to) inImu = true;
      if (rel >= s.from + 30 && rel < s.to + IMU_HOLD_MS - 30) inBlank = true;
    }
    if (inImu && rel % IMU_READ_MS == 0) f.setExternalMotionUntil(now + IMU_HOLD_MS);
    long ir = synthIR75(k), red = ir * 9 / 10;
    f.ingestSamples(&red, &ir, 1, now);
    PPGFinger::RbvPair p;
    while (f.takeRBVSample(p)) if (inBlank && p.ok) okInBlank++;
    if (inBlank && f.cleanNow()) cleanInBlank++;
    if (f.beatCount() != lastBeats) { lastBeats = f.beatCount(); beats.push_back(rel); }
  }
  return beats;
}

static int beatsIn(const std::vector<unsigned long> &b, unsigned long a, unsigned long z) {
  int n = 0; for (auto t : b) if (t >= a && t < z) n++; return n;
}

static void test_ppg_link() {
  {   // 5 s of IMU movement at 40 s, PPG itself clean: beats stop for 5 + 2 s, then resume
    PPGFinger f; int okB, cleanB;
    auto b = feedPpg(f, 70000, { {40000, 45000} }, okB, cleanB);
    int before = beatsIn(b, 30000, 40000), during = beatsIn(b, 40100, 46900), after = beatsIn(b, 50000, 60000);
    CHECK(before >= 11 && before <= 14, "beats before %d", before);
    CHECK(during == 0, "beats counted during accelerometer blanking: %d", during);
    CHECK(after >= 11 && after <= 14, "beats after %d", after);
    CHECK(okB == 0, "RBV pairs marked ok during blanking: %d", okB);
    CHECK(cleanB == 0, "cleanNow true during blanking: %d samples", cleanB);
    CHECK(fabsf(f.bpm() - 75.0f) < 3.0f, "bpm after movement %.1f", f.bpm());
    // no IBI measured across the movement
    double maxIbi = 0; for (size_t i = 1; i < b.size(); i++) if (b[i] > 48000) maxIbi = fmax(maxIbi, (double)(b[i] - b[i - 1]));
    CHECK(maxIbi < 900, "IBI across movement leaked into history (max IBI after = %.0f ms)", maxIbi);
    unsigned long firstAfter = 0; for (auto t : b) if (t >= 45000) { firstAfter = t; break; }
    printf("PPG link: 5 s movement -> 0 beats counted, RBV pairs dropped, first beat %.1f s after movement ends, bpm %.1f\n",
           (firstAfter - 45000) / 1000.0, f.bpm());
  }
  {   // 30 s of continuous movement: blanking must NOT be cut short by the 15 s safety valve
    PPGFinger f; int okB, cleanB;
    auto b = feedPpg(f, 90000, { {40000, 70000} }, okB, cleanB);
    int during = beatsIn(b, 40100, 71900), after = beatsIn(b, 75000, 85000);
    CHECK(during == 0, "beats during 30 s movement: %d (safety valve cut in?)", during);
    CHECK(after >= 11, "beats after long movement %d", after);
    printf("PPG link: 30 s continuous movement -> blanked the whole time (valve does not cut it), recovers after\n");
  }
  {   // no IMU calls at all: identical behaviour to before (no blanking)
    PPGFinger f; int okB, cleanB;
    auto b = feedPpg(f, 60000, {}, okB, cleanB);
    CHECK(beatsIn(b, 20000, 60000) >= 48, "no-IMU run lost beats (%d)", beatsIn(b, 20000, 60000));
  }
}


// ------------------------------------------------------------------ RBV rate / L3 (synthetic Hb series)
struct RbvRes { bool everSet; double firstSetMin; };
static RbvRes runRbv(double ratePerHr, double noiseSd, double gapStartMin, double gapEndMin, int seed, double totalMin,
                     double kinkMin = 0, double kinkRate = 0, double *clearMin = nullptr) {
  std::mt19937 g(seed); std::normal_distribution<double> nd(0, noiseSd);
  RBVEstimator e; unsigned long t0 = 1000000UL; g_ms = t0; e.start(t0);
  RbvRes r{false, 0};
  for (unsigned long t = t0; t < t0 + (unsigned long)(totalMin * 60000.0); t += 1000) {
    g_ms = t; double min = (t - t0) / 60000.0;
    double rbvTrue = 100.0 + ratePerHr * (min > 3.0 ? (min - 3.0) / 60.0 : 0.0);
    if (kinkMin > 0 && min > kinkMin) rbvTrue = 100.0 + ratePerHr * ((kinkMin - 3.0) / 60.0) + kinkRate * ((min - kinkMin) / 60.0);
    if ((t - t0) % 5000 == 0 && t != t0 && !(min >= gapStartMin && min < gapEndMin)) e.acceptHb((float)(12.0 / (rbvTrue / 100.0) + nd(g)), t);
    e.tick(t);
    RbvEvent ev = e.takeEvent();
    if (ev == RBV_EVT_L3_SET && !r.everSet) { r.everSet = true; r.firstSetMin = min; }
    if (ev == RBV_EVT_L3_CLEAR && clearMin && *clearMin < 0) *clearMin = min;
  }
  return r;
}

static void test_rbv() {
  g_demoMode = false;
  struct Sc { const char *name; double rate, noise, gs, ge; bool expectFire; } sc[] = {
    {"flat, noise 0.10 g/dL", 0, 0.10, 0, 0, false}, {"-3 %/h, noise 0.10", -3, 0.10, 0, 0, false},
    {"-8 %/h, noise 0.10", -8, 0.10, 0, 0, true},    {"-8 %/h, noise 0.25", -8, 0.25, 0, 0, true},
    {"flat, noise 0.25", 0, 0.25, 0, 0, false},       {"-8 %/h, 15 min data gap", -8, 0.10, 60, 75, true},
    {"-3 %/h, 15 min data gap", -3, 0.10, 60, 75, false},
  };
  for (auto &s : sc) {
    int fired = 0; double earliest = 1e9;
    for (int k = 0; k < 40; k++) { RbvRes r = runRbv(s.rate, s.noise, s.gs, s.ge, 100 + k, 240); if (r.everSet) { fired++; earliest = fmin(earliest, r.firstSetMin); } }
    printf("RBV %-26s L3 in %2d/40 runs%s", s.name, fired, fired ? "" : "\n");
    if (fired) printf(", earliest %.0f min\n", earliest);
    CHECK(s.expectFire ? fired == 40 : fired == 0, "%s: fired %d/40", s.name, fired);
  }
  double clr = -1; RbvRes k = runRbv(0, 0.10, 0, 0, 7, 200, 0, 0, &clr);   // kink test: -10 %/h then flat
  { RBVEstimator e; unsigned long t0 = 1000000; e.start(t0); double setAt = -1, clearAt = -1;
    for (unsigned long t = t0; t < t0 + 120UL * 60000UL; t += 1000) { g_ms = t; double m = (t - t0) / 60000.0;
      double hrs = m < 3 ? 0 : (m < 40 ? (m - 3) / 60 : 37.0 / 60); double rbv = 100 - 10 * hrs;
      if ((t - t0) % 5000 == 0 && t != t0) e.acceptHb(12.0 / (rbv / 100.0), t);
      e.tick(t); RbvEvent ev = e.takeEvent();
      if (ev == RBV_EVT_L3_SET && setAt < 0) setAt = m;
      if (ev == RBV_EVT_L3_CLEAR && clearAt < 0) clearAt = m; }
    printf("RBV -10 %%/h for 37 min then flat: L3 set %.1f min, cleared %.1f min\n", setAt, clearAt);
    CHECK(setAt > 15 && setAt < 25 && clearAt > 45 && clearAt < 65, "kink: set %.1f clear %.1f", setAt, clearAt); }
  (void)k;
  // demo mode: 'v' presses lower RBV by exactly 1 point each, whatever Hb0 is
  for (float hb0 : {10.0f, 12.8f, 16.0f}) {
    g_demoMode = true; RBVEstimator e; unsigned long t0 = 1000000; e.start(t0);
    for (unsigned long t = t0; t <= t0 + 40000UL; t += 1000) { g_ms = t; if ((t - t0) % 5000 == 0 && t != t0) e.acceptHb(hb0, t); e.tick(t); }
    float before = e.rbv(); unsigned long t = t0 + 41000UL; g_ms = t;
    for (int k2 = 1; k2 <= 3; k2++) { e.simStep(); e.tick(t); t += 1000; g_ms = t;
      CHECK(fabsf(before - e.rbv() - k2) < 1e-3f && fabsf(e.hb() - hb0 * 100.0f / e.rbv()) < 1e-3f, "sim press %d at Hb0 %.1f", k2, hb0); }
    e.simClear(); e.tick(t);
    CHECK(fabsf(e.rbv() - before) < 1e-3f, "sim clear at Hb0 %.1f", hb0);
  }
  // demo mode: a 0.4 point drift (-12 %/h on the 60 s window) must NOT set L3; 3 v presses must
  { g_demoMode = true; RBVEstimator e; unsigned long t0 = 1000000; e.start(t0); bool set = false, set2 = false; int presses = 0;
    for (unsigned long t = t0; t < t0 + 300000UL; t += 1000) { g_ms = t; double s = (t - t0) / 1000.0;
      double d = s < 30 ? 0.0 : (s < 150 ? (s - 30) / 120.0 : 1.0); double rbv = 100.0 - 0.4 * d + 0.03 * sin(s);
      if ((t - t0) % 5000 == 0 && t != t0) e.acceptHb((float)(12.0 / (rbv / 100.0)), t);
      e.tick(t); if (e.takeEvent() == RBV_EVT_L3_SET) set = true; }
    for (unsigned long t = t0 + 300000UL; t < t0 + 400000UL; t += 1000) { g_ms = t;
      if ((t - t0) % 5000 == 0) e.acceptHb(12.0f, t);
      if (presses < 3 && (t - t0) % 4000 == 0) { e.simStep(); presses++; }
      e.tick(t); if (e.takeEvent() == RBV_EVT_L3_SET) set2 = true; }
    CHECK(!set, "L3 set on a 0.4 point drift"); CHECK(set2, "3 v presses did not set L3");
    printf("RBV demo: 0.4 point drift -> no L3; 3 v presses -> L3\n"); }
  g_demoMode = false;
}

// ------------------------------------------------------------------ Hb features / model vs Python
static void test_features(const char *dir) {
  std::string base = dir;
  auto loadSubj = [&](int s, float *r, float *q) {
    char path[512]; snprintf(path, sizeof path, "%s/raw_per_subject/%d.csv", base.c_str(), s);
    FILE *f = fopen(path, "r"); if (!f) return 0; char l[256]; if (!fgets(l, sizeof l, f)) { fclose(f); return 0; }
    int n = 0; double a, b; while (fgets(l, sizeof l, f) && n < 400) if (sscanf(l, "%lf,%lf", &a, &b) == 2) { r[n] = a; q[n] = b; n++; }
    fclose(f); return n;
  };
  FILE *v = fopen("training/hb_testvectors.csv", "r");
  if (!v) { printf("features: training/hb_testvectors.csv not found (run from the package folder) -- skipped\n"); return; }
  char line[256]; if (!fgets(line, sizeof line, v)) { fclose(v); return; }
  int s, o, n = 0; double hp, maxd = 0;
  while (fscanf(v, "%d,%d,%lf\n", &s, &o, &hp) == 3) {
    float r[400], q[400], hb; if (!loadSubj(s, r, q)) continue;
    bool ok = rbvPredictHb(r + o, q + o, HB_WINDOW_SAMPLES, &hb);
    CHECK(ok, "subject %d degenerate", s);
    if (ok) { maxd = fmax(maxd, fabs(hb - hp)); n++; }
  }
  fclose(v);
  CHECK(n > 0 && maxd < 1e-3, "Hb C++ vs Python max diff %.2e over %d windows", maxd, n);
  printf("features: Hb model C++ vs Python, %d windows, max |diff| %.2e g/dL\n", n, maxd);
}


// ------------------------------------------------------------------ v11 features
static void test_v11() {
  unsigned long t = 200000;
  // buttons: AUTO T0 correction window and the ENDED stage
  {
    ButtonFsm f; BtnContext c; c.stage = STAGE_2_MONITORING; c.alarmRinging = false; c.t0Fix = true;
    CHECK(f.onRelease(1500, c, t) == BA_START_T0, "stage 2 + t0Fix: 1.5 s hold re-sets T0");
    c.t0Fix = false;
    CHECK(f.onRelease(1500, c, t) == BA_NONE, "stage 2 without t0Fix: 1.5 s hold does nothing");
    c.t0Fix = true; c.alarmRinging = true;
    CHECK(f.onRelease(2500, c, t) == BA_DISMISS, "alarm ringing beats t0Fix");
    ButtonFsm g; BtnContext e; e.stage = STAGE_ENDED; e.alarmRinging = false; e.t0Fix = false;
    CHECK(g.onRelease(1500, e, t) == BA_NONE, "ended: 1.5 s hold nothing");
    CHECK(g.onRelease(3200, e, t) == BA_ASK_NEW_PATIENT && g.pending, "ended: 3 s hold opens the prompt");
    g.onRelease(80, e, t + 400);
    CHECK(g.onRelease(80, e, t + 600) == BA_DO_NEW_PATIENT, "ended: double-click confirms");
  }
  // irregular rhythm detector
  {
    std::mt19937 rng(5);
    std::normal_distribution<float> sinus(0.0f, 15.0f);          // sinus rhythm, 800 ms +/- 15 ms
    std::uniform_real_distribution<float> af(450.0f, 1150.0f);   // AF-like, irregularly irregular
    IrregularDetector d; d.reset(); unsigned long now = 1000; bool everOn = false;
    for (int i = 0; i < 400; i++) { d.push(800.0f + sinus(rng)); now += 800; d.update(now); everOn |= d.on; }
    printf("irregular: sinus 800+/-15 ms -> nRMSSD %.3f TPR %.2f on=%d\n", d.nrmssd, d.tpr, (int)everOn);
    CHECK(!everOn && !d.cond, "sinus rhythm not flagged");
    unsigned long firstOn = 0;
    for (int i = 0; i < 300; i++) { d.push(af(rng)); now += 800; d.update(now); if (d.on && !firstOn) firstOn = now; }
    printf("irregular: AF-like 450-1150 ms -> nRMSSD %.3f TPR %.2f on=%d\n", d.nrmssd, d.tpr, (int)d.on);
    CHECK(d.on, "AF-like rhythm flagged");
    for (int i = 0; i < 400; i++) { d.push(800.0f + sinus(rng)); now += 800; d.update(now); }
    CHECK(!d.on, "back to sinus clears the warning");
    // occasional ectopic beat (1 in 20) on sinus: should not flag
    IrregularDetector d2; d2.reset(); bool on2 = false; unsigned long n2 = 1000;
    for (int i = 0; i < 400; i++) { float v = 800.0f + sinus(rng); if (i % 20 == 10) v = 500; if (i % 20 == 11) v = 1100; d2.push(v); n2 += 800; d2.update(n2); on2 |= d2.on; }
    printf("irregular: sinus + 1 ectopic per 20 beats -> nRMSSD %.3f TPR %.2f on=%d\n", d2.nrmssd, d2.tpr, (int)on2);
  }
  // low perfusion tracker
  {
    LowPerfTracker lp; lp.reset(); lp.setRef(2.0f); unsigned long now = 1000;
    for (int i = 0; i < 120; i++) { lp.update(true, true, 1.2f, now, 60000); now += 1000; }
    CHECK(!lp.on, "PI 60%% of ref: no warning");
    for (int i = 0; i < 59; i++) { lp.update(true, true, 0.8f, now, 60000); now += 1000; }
    CHECK(!lp.on, "PI 40%% of ref for 59 s: not yet");
    for (int i = 0; i < 3; i++) { lp.update(true, true, 0.8f, now, 60000); now += 1000; }
    CHECK(lp.on, "PI 40%% of ref for 61 s: warning on");
    for (int i = 0; i < 120; i++) { lp.update(true, false, 0.0f, now, 60000); now += 1000; }
    CHECK(lp.on, "no clear beats: warning neither set nor cleared (left to NO PULSE / SIGNAL POOR)");
    for (int i = 0; i < 62; i++) { lp.update(true, true, 1.5f, now, 60000); now += 1000; }
    CHECK(!lp.on, "PI back above 60%% for 60 s: cleared");
  }
  // RBV save / load across a restart (millis() starts again near 0)
  {
    g_demoMode = false;
    RBVEstimator a; unsigned long t0 = 1000000; a.start(t0); unsigned long tEnd = t0 + 50UL * 60000UL;
    for (unsigned long tt = t0; tt <= tEnd; tt += 1000) { g_ms = tt; double m = (tt - t0) / 60000.0;
      double rbv = 100 - 9.0 * (m < 3 ? 0 : (m - 3) / 60.0);
      if ((tt - t0) % 5000 == 0 && tt != t0) a.acceptHb(12.0 / (rbv / 100.0), tt);
      a.tick(tt); }
    static RbvSnap sn; a.save(sn, tEnd);
    RBVEstimator b; unsigned long now2 = 3000; g_ms = now2; b.load(sn, now2);
    printf("RBV restore: before rbv %.2f rate %.2f idh %d | after rbv %.2f rate %.2f idh %d\n",
           a.rbv(), a.rate(), (int)a.idhSoon(), b.rbv(), b.rate(), (int)b.idhSoon());
    CHECK(b.hb0Locked() && fabs(b.hb0() - a.hb0()) < 1e-4, "hb0 restored");
    CHECK(fabs(b.rbv() - a.rbv()) < 0.01 && b.rateReady() && fabs(b.rate() - a.rate()) < 0.01, "rbv and rate restored");
    CHECK(b.idhSoon() == a.idhSoon(), "L3 state restored");
    // both carry on with the same data and stay in step
    for (unsigned long k = 1000; k <= 10UL * 60000UL; k += 1000) {
      unsigned long ta = tEnd + k, tb = now2 + k; double m = (ta - t0) / 60000.0; double rbv = 100 - 9.0 * (m - 3) / 60.0;
      if (k % 5000 == 0) { a.acceptHb(12.0 / (rbv / 100.0), ta); b.acceptHb(12.0 / (rbv / 100.0), tb); }
      g_ms = ta; a.tick(ta); g_ms = tb; b.tick(tb);
    }
    CHECK(fabs(b.rbv() - a.rbv()) < 0.05 && fabs(b.rate() - a.rate()) < 0.05 && b.idhSoon() == a.idhSoon(), "restored copy stays in step");
  }
  // decision table (ML Movement Handoff, Step 1)
  {
    CHECK(decidePulse(MOV_HEAVY, false, true, true, 0.99f) == PD_DISCARD, ">= 300 mg: discard");
    CHECK(decidePulse(MOV_MOVING, false, true, true, 0.90f) == PD_KEEP, "moving, r 0.90: keep (no template update)");
    CHECK(decidePulse(MOV_MOVING, false, true, true, 0.85f) == PD_DISCARD, "moving, r 0.85: discard");
    CHECK(decidePulse(MOV_MOVING, true, true, true, 0.99f) == PD_DISCARD, "moving, jump: discard");
    CHECK(decidePulse(MOV_STILL, true, true, true, 0.99f) == PD_DISCARD, "still, jump: discard");
    CHECK(decidePulse(MOV_STILL, false, true, true, 0.86f) == PD_KEEP_UPDATE, "still, r 0.86: keep + update");
    CHECK(decidePulse(MOV_STILL, false, true, true, 0.50f) == PD_KEEP_ODD, "still, r 0.50: keep, flag odd");
    CHECK(decidePulse(MOV_MOVING, false, true, false, 1.0f) == PD_DISCARD, "moving, no template yet: discard");
    CHECK(decidePulse(MOV_STILL, false, true, false, 1.0f) == PD_KEEP_UPDATE, "still, no template yet: keep, build it");
    CHECK(decidePulse(MOV_STILL, false, false, true, 1.0f) == PD_KEEP, "still, no shape: keep, no update");
  }
  // 10 s window check
  {
    WindowSqi w; w.reset(); unsigned long now = 1000; w.tick(now);
    for (int i = 0; i < 13; i++) { now += 800; w.onBeat(now); }               // 75 bpm
    now = 1000 + SQI_WIN_MS; CHECK(w.tick(now) && w.usable, "75 bpm, no gaps: usable (hr %.0f)", w.hr);
    for (int i = 0; i < 4; i++) w.onBeat(now + 800 + i * 800);                 // then a 6.8 s gap
    now += SQI_WIN_MS; CHECK(w.tick(now) && !w.usable, "gap > 3 s: not usable");
    for (int i = 0; i < 12; i++) w.onBeat(now + 300 + i * 300);                // 200 bpm
    now += SQI_WIN_MS; CHECK(w.tick(now) && !w.usable, "HR 200: not usable (hr %.0f)", w.hr);
    {   // fresh window with AF-like beats running through it
      WindowSqi a; a.reset(); std::mt19937 rr(3); std::uniform_real_distribution<float> af(450.0f, 1150.0f);
      unsigned long t0 = 500000; a.tick(t0); unsigned long tb = t0 - 600; a.onBeat(tb);
      while (tb + 1150 < t0 + SQI_WIN_MS) { tb += (unsigned long)af(rr); a.onBeat(tb); }
      bool tk = a.tick(t0 + SQI_WIN_MS);
      printf("window: AF-like intervals 450-1150 ms -> usable=%d hr %.0f\n", (int)a.usable, a.hr);
      CHECK(tk && a.usable, "AF-like intervals: still usable (no max/min ratio rule)");
    }
  }
  // pulse shape: still (template), then moving or still with clean or distorted pulses
  {
    auto run = [](float artAmp, bool moveLater, int &beatsLater, uint32_t &rejects, uint32_t &odd, float &rEnd) {
      PPGFinger f; std::mt19937 r(9); std::normal_distribution<float> nz(0.0f, 1.0f);
      unsigned long lastB = 0; beatsLater = 0;
      for (long k = 0; k < 6000; k++) {                       // 60 s: 30 s still, then 30 s test phase
        unsigned long now = 5000UL + k * 10UL; g_ms = now;
        bool later = k >= 3000;
        if (later && moveLater && k % 2 == 0) f.setShapeCheckUntil(now + IMU_HOLD_MS);
        double t = k * 0.01;
        double art = later ? artAmp * (sin(2 * M_PI * 2.7 * t) + 0.6 * sin(2 * M_PI * 4.3 * t + 1.0)) + 60.0 * nz(r) : 0.0;
        long ir = synthIR75(k) + (long)art, red = ir * 9 / 10;
        f.ingestSamples(&red, &ir, 1, now);
        PPGFinger::RbvPair p; while (f.takeRBVSample(p)) {}
        if (f.beatCount() != lastB) { lastB = f.beatCount(); if (later && k > 3200) beatsLater++; }
      }
      rejects = f.shapeRejects(); odd = f.oddPulses(); rEnd = f.lastShapeCorr();
      return f.shapeTemplateReady();
    };
    int b0, b1, b2; uint32_t r0, r1, r2, o0, o1, o2; float c0, c1, c2;
    bool t0 = run(0.0f, true, b0, r0, o0, c0);
    run(300.0f, true, b1, r1, o1, c1);
    run(300.0f, false, b2, r2, o2, c2);
    printf("shape: template ready=%d; moving + clean pulses -> %d kept, %u discarded (r %.2f)\n", (int)t0, b0, (unsigned)r0, c0);
    printf("shape: moving + distorted pulses -> %d kept, %u discarded\n", b1, (unsigned)r1);
    printf("shape: still + same distortion -> %d kept, %u discarded, %u flagged odd\n", b2, (unsigned)r2, (unsigned)o2);
    CHECK(t0, "template built from the first still beats");
    CHECK(r0 == 0 && b0 >= 34, "clean pulses kept while moving (%d, %u discarded)", b0, (unsigned)r0);
    CHECK(r1 >= 10, "distorted pulses discarded while moving (%u)", (unsigned)r1);
    CHECK(r2 == 0 && o2 >= 5, "still hand: odd pulses kept and flagged, never discarded (%u odd)", (unsigned)o2);
  }
  // vasoconstriction-like: same pulse shape, 41 % smaller (Jung et al., 2026): r unchanged, nothing flagged
  {
    PPGFinger f; unsigned long lastB = 0; int later = 0;
    for (long k = 0; k < 6000; k++) {
      unsigned long now = 5000UL + k * 10UL; g_ms = now;
      double t = k * 0.01, ph = fmod(t * 75.0 / 60.0, 1.0), pulse = 0.5 * (1.0 - cos(2.0 * M_PI * ph));
      double amp = k < 3000 ? 900.0 : 900.0 * 0.59;
      long ir = (long)(60000.0 - amp * pulse), red = ir * 9 / 10;
      f.ingestSamples(&red, &ir, 1, now);
      PPGFinger::RbvPair p; while (f.takeRBVSample(p)) {}
      if (f.beatCount() != lastB) { lastB = f.beatCount(); if (k > 3200) later++; }
    }
    printf("shape: pulse 41%% smaller, same shape -> r %.3f, odd %u, %d beats kept\n", f.lastShapeCorr(), (unsigned)f.oddPulses(), later);
    CHECK(f.lastShapeCorr() > 0.99f && f.oddPulses() == 0 && later >= 34, "smaller pulses: r unchanged, kept, not odd");
  }
}

int main(int argc, char **argv) {
  test_strings();
  test_buttons();
  test_shutdown_and_usb();
  test_trackers();
  test_sampleclock();
  test_hrv_window();
  test_pvi_tracker();
  test_gating();
  test_pulse_size();
  test_nopulse();
  test_contact_settle();
  test_warmup_bpm();
  test_detector();
  test_ppg_link();
  test_rbv();
  test_v11();
  if (argc > 1) test_features(argv[1]);
  printf("\n%d checks passed, %d failed -> %s\n", g_pass, g_fail, g_fail ? "FAIL" : "PASS");
  return g_fail ? 1 : 0;
}
