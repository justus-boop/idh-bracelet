#pragma once
// ---------------------------------------------------------------------------
// logic.h -- plain C++ decision logic (no Arduino calls, so host_tests/ can
// run it): button actions, alarm gates (L3 / technical), SIGNAL POOR, NO PULSE,
// buzzer patterns, and every on-screen string (English / Bahasa Indonesia).
// ---------------------------------------------------------------------------
#include <stdint.h>
#include <math.h>
#include <algorithm>
#include "config.h"

enum Stage : uint8_t { STAGE_1_BASELINE = 0, STAGE_WAIT_T0, STAGE_2_MONITORING, STAGE_ENDED };

// ============================ Button ======================================
// Release after a HOLD (>= 1 s):
//   alarm ringing:        >= 2 s dismiss (nothing else, so a nurse leaning on the
//                         button cannot start a new patient during an alarm)
//   otherwise:            1-3 s arm T0 (Stage 1) / start T0 (WAIT_T0, or re-set T0
//                         shortly after an AUTO T0)
//                         >= 3 s END SESSION? (NEW PATIENT? once ended) -> double-click within 5 s confirms
// CLICKS (< 1 s), counted in a series while each comes within 0.5 s of the last:
//   1 click  -> nothing (one-page screen)
//   2 clicks -> confirms NEW PATIENT while the prompt is open
//   3 clicks -> turn the screen 90 degrees (decided 0.5 s after the last click)
//   5 clicks -> switch language (any time except while the prompt is open)
enum BtnAction : uint8_t { BA_NONE = 0, BA_ROTATE, BA_ARM_T0, BA_START_T0, BA_DISMISS,
                           BA_ASK_NEW_PATIENT, BA_DO_NEW_PATIENT, BA_CANCELLED, BA_TOGGLE_LANG,
                           BA_ASK_SHUTDOWN, BA_DO_SHUTDOWN };
enum BtnPreview : uint8_t { PV_NONE = 0, PV_ARM, PV_START, PV_DISMISS, PV_NEW, PV_SHUT };   // shown while held
struct BtnContext { Stage stage; bool alarmRinging; bool t0Fix; };   // t0Fix: AUTO T0 can still be corrected

struct ButtonFsm {
  bool pending = false;          // NEW PATIENT? waiting for the double-click
  bool shutPending = false;      // SHUT DOWN? waiting for the second 6 s hold
  unsigned long shutDeadlineMs = 0;
  unsigned long deadlineMs = 0;
  uint8_t clicks = 0;            // clicks in the current series
  uint8_t confirmClicks = 0;     // for the screen: clicks counted toward the double-click
  unsigned long lastClickMs = 0;

  static BtnAction holdAction(unsigned long holdMs, const BtnContext &c) {
    if (holdMs >= BTN_SHUTDOWN_MS) return BA_ASK_SHUTDOWN;      // works while an alarm rings too
    if (c.alarmRinging) return holdMs >= BTN_DISMISS_MS ? BA_DISMISS : BA_NONE;
    if (holdMs >= BTN_NEWPATIENT_MS) return BA_ASK_NEW_PATIENT;
    if (holdMs >= BTN_ACTION_MS) {
      if (c.stage == STAGE_1_BASELINE) return BA_ARM_T0;
      if (c.stage == STAGE_WAIT_T0) return BA_START_T0;
      if (c.stage == STAGE_2_MONITORING && c.t0Fix) return BA_START_T0;
    }
    return BA_NONE;
  }
  static BtnPreview preview(unsigned long holdMs, const BtnContext &c) {
    switch (holdAction(holdMs, c)) {
      case BA_DISMISS: return PV_DISMISS;
      case BA_ASK_NEW_PATIENT: return PV_NEW;
      case BA_ASK_SHUTDOWN: return PV_SHUT;
      case BA_ARM_T0: return PV_ARM;
      case BA_START_T0: return PV_START;
      default: return PV_NONE;
    }
  }
  BtnAction onRelease(unsigned long holdMs, const BtnContext &c, unsigned long now) {
    if (holdMs >= BTN_ACTION_MS) {                 // a hold, not a click
      clicks = 0;
      if (shutPending) {
        shutPending = false;
        return holdMs >= BTN_SHUTDOWN_MS && (long)(now - shutDeadlineMs) < 0 ? BA_DO_SHUTDOWN : BA_CANCELLED;
      }
      if (pending) { pending = false; confirmClicks = 0; return BA_CANCELLED; }
      BtnAction a = holdAction(holdMs, c);
      if (a == BA_ASK_SHUTDOWN) { shutPending = true; shutDeadlineMs = now + BTN_SHUTDOWN_WINDOW_MS; }
      if (a == BA_ASK_NEW_PATIENT) { pending = true; deadlineMs = now + BTN_CONFIRM_WINDOW_MS; confirmClicks = 0; }
      return a;
    }
    if (shutPending) { clicks = 0; return BA_NONE; }          // clicks do nothing while SHUT DOWN? is open
    if (clicks && now - lastClickMs <= BTN_CLICK_GAP_MS) { if (clicks < 255) clicks++; }
    else clicks = 1;
    lastClickMs = now;
    if (pending) {
      if ((long)(now - deadlineMs) >= 0) { pending = false; clicks = 0; confirmClicks = 0; return BA_CANCELLED; }
      confirmClicks = clicks;
      if (clicks >= 2) { pending = false; clicks = 0; confirmClicks = 0; return BA_DO_NEW_PATIENT; }
      return BA_NONE;
    }
    if (clicks >= BTN_LANG_CLICKS) { clicks = 0; return BA_TOGGLE_LANG; }
    return BA_NONE;
  }
  // call every loop: closes a click series and times out the NEW PATIENT prompt
  BtnAction tick(unsigned long now, const BtnContext &c) {
    if (pending && (long)(now - deadlineMs) >= 0) { pending = false; clicks = 0; confirmClicks = 0; return BA_CANCELLED; }
    if (shutPending && (long)(now - shutDeadlineMs) >= 0) { shutPending = false; return BA_CANCELLED; }
    if (clicks && now - lastClickMs > BTN_CLICK_GAP_MS) {
      uint8_t n = clicks; clicks = 0;
      if (pending) { confirmClicks = 0; return BA_NONE; }   // one slow click: start the double-click again
      (void)c;
      if (n == BTN_ROTATE_CLICKS) return BA_ROTATE;
    }
    return BA_NONE;
  }
  void reset() { pending = shutPending = false; clicks = confirmClicks = 0; }
};

// ============================ Irregular rhythm ============================
// Warning only. Over the last IRR_WINDOW beat intervals (taken before the beat
// filter, so irregular ones count): RMSSD / mean > IRR_NRMSSD_MIN AND turning point
// ratio inside [IRR_TPR_LO, IRR_TPR_HI] (Dash et al., 2009). On after IRR_SET_MS
// of that, off after IRR_CLEAR_MS without it.
struct IrregularDetector {
  float buf[IRR_WINDOW]; uint8_t n = 0, head = 0;
  bool cond = false, on = false;
  float nrmssd = 0, tpr = 0;
  unsigned long condSince = 0, offSince = 0;
  void reset() { n = head = 0; cond = on = false; nrmssd = tpr = 0; condSince = offSince = 0; }
  void push(float ibi) {
    buf[head] = ibi; head = (head + 1) % IRR_WINDOW; if (n < IRR_WINDOW) n++;
    if (n < IRR_WINDOW) { cond = false; return; }
    float sum = 0, ss = 0; uint8_t turns = 0;
    for (uint8_t k = 0; k < IRR_WINDOW; k++) {
      float v = buf[(head + k) % IRR_WINDOW]; sum += v;
      if (k > 0) { float d = v - buf[(head + k - 1) % IRR_WINDOW]; ss += d * d; }
      if (k > 0 && k < IRR_WINDOW - 1) {
        float a = buf[(head + k - 1) % IRR_WINDOW], c = buf[(head + k + 1) % IRR_WINDOW];
        if ((v > a && v > c) || (v < a && v < c)) turns++;
      }
    }
    float mean = sum / IRR_WINDOW;
    nrmssd = mean > 1.0f ? sqrtf(ss / (IRR_WINDOW - 1)) / mean : 0.0f;
    tpr = (float)turns / (IRR_WINDOW - 2);
    cond = nrmssd > IRR_NRMSSD_MIN && tpr > IRR_TPR_LO && tpr < IRR_TPR_HI;
  }
  void update(unsigned long now) {
    if (cond) { offSince = 0; if (!condSince) condSince = now ? now : 1; if (!on && now - condSince >= IRR_SET_MS) on = true; }
    else { condSince = 0; if (!offSince) offSince = now ? now : 1; if (on && now - offSince >= IRR_CLEAR_MS) on = false; }
  }
};

// ============================ SDNN: 5 min window ==========================
// SDNN depends on how long you record, so it is always taken over the standard short-term
// recording of 5 min (Task Force of the ESC and NASPE, 1996), not over "the last N beats".
// Holds the kept beat intervals of the last HRV_WINDOW_MS. update() (once a second) gives
// sdnn, cover (share of the window that kept intervals add up to) and valid:
//   valid = recording has run the full window AND cover >= HRV_MIN_COVER AND 2+ intervals.
// Intervals are not pushed while PVi/SDNN are off, so those periods lower the cover.
struct HrvWindow {
  uint32_t t[HRV_MAX_N]; uint16_t ibi[HRV_MAX_N];
  uint16_t head = 0, n = 0;
  uint32_t firstMs = 0;                 // when the first interval of this recording arrived
  float sdnn = 0, cover = 0; bool valid = false;
  void reset() { head = n = 0; firstMs = 0; sdnn = cover = 0; valid = false; }
  void push(unsigned long now, float ms) {
    if (ms < 1.0f || ms > 65000.0f) return;
    if (!firstMs) firstMs = (uint32_t)now ? (uint32_t)now : 1;
    t[head] = (uint32_t)now; ibi[head] = (uint16_t)(ms + 0.5f);
    head = (head + 1) % HRV_MAX_N; if (n < HRV_MAX_N) n++;
  }
  // forget intervals that arrived at or after `since` (the recording keeps its start time)
  void dropSince(unsigned long since) {
    while (n) {
      uint16_t last = (head + HRV_MAX_N - 1) % HRV_MAX_N;
      if ((int32_t)(t[last] - (uint32_t)since) < 0) break;
      head = last; n--;
    }
    valid = false;
  }
  void update(unsigned long nowL, unsigned long winMs, float minCover) {
    uint32_t now = (uint32_t)nowL;
    float sum = 0; uint16_t cnt = 0;
    for (uint16_t i = 0; i < n; i++) {
      uint16_t k = (head + HRV_MAX_N - 1 - i) % HRV_MAX_N;
      if ((uint32_t)(now - t[k]) >= winMs) break;
      sum += ibi[k]; cnt++;
    }
    cover = winMs ? sum / (float)winMs : 0.0f;
    sdnn = 0; valid = false;
    if (cnt < 2) return;
    float mean = sum / cnt, sq = 0;
    for (uint16_t i = 0; i < cnt; i++) {
      uint16_t k = (head + HRV_MAX_N - 1 - i) % HRV_MAX_N;
      float d = (float)ibi[k] - mean; sq += d * d;
    }
    sdnn = sqrtf(sq / (cnt - 1));
    valid = firstMs != 0 && (uint32_t)(now - firstMs) >= winMs && cover >= minCover;
  }
};

// ============================ PVi reference + tracking ====================
// Fed once a second with the current PVi and whether it may be used (valid = PVi on, hand
// still, signal clean). Reference: median of the first cfgPviRefSamples() valid values, so it
// is set in the first minutes and does not depend on the T0 button. Tracking: median of the
// valid values of the last cfgPviTrackMs(); dPct() is that against the reference. L2 follows
// dPct() once `due` (T+60 reached), judged only on seconds that have a valid value.
static inline float medianOf(float *v, int n) {
  if (n <= 0) return 0.0f;
  std::sort(v, v + n);
  return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}
struct PviTracker {
  float refV[PVI_REF_SAMPLES]; uint32_t refT[PVI_REF_SAMPLES]; uint16_t refN = 0;
  bool refSet = false; float ref = 0;
  float trkV[PVI_TRACK_MAX]; uint32_t trkT[PVI_TRACK_MAX]; uint16_t trkHead = 0, trkN = 0;
  float track = 0; bool trackOk = false;
  bool l2On = false;
  void reset() { refN = 0; refSet = false; ref = 0; trkHead = trkN = 0; track = 0; trackOk = false; l2On = false; }
  void restore(bool haveRef, float refValue, bool l2) { reset(); refSet = haveRef && refValue > 0.01f; ref = refSet ? refValue : 0.0f; l2On = l2 && refSet; }
  bool dValid() const { return refSet && trackOk && ref >= 0.01f; }
  float dPct() const { return dValid() ? (track - ref) / ref * 100.0f : 0.0f; }
  // forget values from `since` on (a warning that switches PVi off was already true for a while)
  void dropSince(unsigned long since) {
    uint32_t s = (uint32_t)since;
    if (!refSet) while (refN && (int32_t)(refT[refN - 1] - s) >= 0) refN--;
    while (trkN) {
      uint16_t last = (trkHead + PVI_TRACK_MAX - 1) % PVI_TRACK_MAX;
      if ((int32_t)(trkT[last] - s) < 0) break;
      trkHead = last; trkN--;
    }
    trackOk = false;
  }
  void tick(unsigned long nowL, bool valid, float pvi, bool due) {
    uint32_t now = (uint32_t)nowL;
    if (valid && pvi > 0.0f) {
      if (!refSet) {
        refV[refN] = pvi; refT[refN] = now; refN++;
        if (refN >= cfgPviRefSamples()) {
          float tmp[PVI_REF_SAMPLES]; for (uint16_t i = 0; i < refN; i++) tmp[i] = refV[i];
          ref = medianOf(tmp, refN); refSet = true;
        }
      }
      trkV[trkHead] = pvi; trkT[trkHead] = now;
      trkHead = (trkHead + 1) % PVI_TRACK_MAX; if (trkN < PVI_TRACK_MAX) trkN++;
    }
    float tmp[PVI_TRACK_MAX]; uint16_t cnt = 0;
    for (uint16_t i = 0; i < trkN; i++) {
      uint16_t k = (trkHead + PVI_TRACK_MAX - 1 - i) % PVI_TRACK_MAX;
      if ((uint32_t)(now - trkT[k]) >= cfgPviTrackMs()) break;
      tmp[cnt++] = trkV[k];
    }
    trackOk = cnt >= cfgPviTrackMin();
    if (trackOk) track = medianOf(tmp, cnt);
    if (valid && due && dValid()) {
      float d = dPct();
      if (!l2On && d > THRESH_DPVI_PERCENT) l2On = true;
      else if (l2On && d < THRESH_DPVI_PERCENT - PVI_L2_HYST) l2On = false;
    }
  }
};

// ============================ L3 pulse size ================================
// Kept beats only (motion gate, pulse shape and beat checks already applied) come in through
// addBeat(). Before the reference is locked they build AC_ref; after that each beat becomes
// x_b = min(AC_b / AC_ref, 1) with the time since the previous beat (capped) for coverage.
// Every cfgPsEvalMs(): m = median x_b of the last cfgPsWindowMs(); valid if the beats cover
// at least PS_MIN_COVERAGE of the window. L3 on below PS_ON (PS_ON_L1 if L1); off when m has
// been above PS_OFF for PS_OFF_SUSTAIN_MS. An invalid window leaves the state alone.
struct PulseSizeTracker {
  float refV[PS_BEAT_MAX]; uint16_t refN = 0;
  float xV[PS_BEAT_MAX]; uint32_t xT[PS_BEAT_MAX]; uint16_t xDt[PS_BEAT_MAX]; uint16_t head = 0, n = 0;
  float tmp[PS_BEAT_MAX];
  uint32_t startMs = 0, lockMs = 0, lastBeatMs = 0, lastEvalMs = 0, offStartMs = 0;
  unsigned long lastValidMs = 0;          // last 10 s evaluation that saw enough kept beats (valid pulse window)
  uint16_t evalBeats = 0;
  bool started = false, refSet = false, offTiming = false;
  float ref = 0, m = 0, sim = 1.0f;       // sim < 1: serial test command scales every new beat
  bool mOk = false, on = false;
  void reset() {
    refN = head = n = 0; startMs = lockMs = lastBeatMs = lastEvalMs = offStartMs = 0; lastValidMs = 0; evalBeats = 0;
    started = refSet = offTiming = false; ref = m = 0; mOk = on = false;      // sim is kept (test command)
  }
  void start(unsigned long now) { reset(); started = true; startMs = lastEvalMs = (uint32_t)now; }
  bool signalOk(unsigned long now) const { return lastValidMs != 0 && now - lastValidMs <= PS_SIGNAL_OK_MS; }
  void pushX(uint32_t t, float x, uint16_t dt) {
    xV[head] = x; xT[head] = t; xDt[head] = dt;
    head = (head + 1) % PS_BEAT_MAX; if (n < PS_BEAT_MAX) n++;
  }
  void addBeat(unsigned long nowL, float ac) {
    if (!started || ac <= 0.0f) return;
    uint32_t now = (uint32_t)nowL; ac *= sim; evalBeats++;
    uint32_t gap = lastBeatMs ? now - lastBeatMs : 0; lastBeatMs = now;
    if (!refSet) { if (refN < PS_BEAT_MAX) refV[refN++] = ac; return; }
    float x = ac / ref; if (x > 1.0f) x = 1.0f;
    pushX(now, x, (uint16_t)(gap > PS_MAX_GAP_MS ? PS_MAX_GAP_MS : gap));
  }
  // once a second. highRisk = L1 set
  void tick(unsigned long nowL, bool highRisk) {
    if (!started) return;
    uint32_t now = (uint32_t)nowL;
    if (!refSet && (uint32_t)(now - startMs) >= cfgPsRefMs() && refN >= cfgPsRefMinBeats()) {
      for (uint16_t i = 0; i < refN; i++) tmp[i] = refV[i];
      ref = medianOf(tmp, refN); refSet = ref > 1.0f; lockMs = now;
    }
    if ((uint32_t)(now - lastEvalMs) < cfgPsEvalMs()) return;
    lastEvalMs = now;
    if (evalBeats >= PS_EVAL_MIN_BEATS) lastValidMs = now ? now : 1;
    evalBeats = 0;
    if (!refSet) return;
    uint16_t cnt = 0; uint32_t cov = 0;
    for (uint16_t i = 0; i < n; i++) {
      uint16_t k = (head + PS_BEAT_MAX - 1 - i) % PS_BEAT_MAX;
      if ((uint32_t)(now - xT[k]) >= cfgPsWindowMs()) break;
      tmp[cnt++] = xV[k]; cov += xDt[k];
    }
    mOk = cnt > 0 && (float)cov >= PS_MIN_COVERAGE * (float)cfgPsWindowMs();
    if (!mOk) { offTiming = false; return; }
    m = medianOf(tmp, cnt);
    if (!on) { if (m < (highRisk ? PS_ON_L1 : PS_ON)) { on = true; offTiming = false; } }
    else if (m > PS_OFF) {
      if (!offTiming) { offTiming = true; offStartMs = now; }
      else if ((uint32_t)(now - offStartMs) >= cfgPsOffSustainMs()) { on = false; offTiming = false; }
    } else offTiming = false;
  }
  // flash snapshot: the history as PS_SNAP_BINS bins of 10 s, newest first: median x * 200,
  // number of beats, coverage in ms. Restored as evenly spaced beats, so m after a restart is
  // close to (not exactly) the m before it.
  void saveBins(unsigned long nowL, uint8_t *bx, uint8_t *bn, uint16_t *bc) {
    uint32_t now = (uint32_t)nowL;
    for (uint8_t b = 0; b < PS_SNAP_BINS; b++) {
      uint16_t cnt = 0; uint32_t cov = 0;
      for (uint16_t i = 0; i < n; i++) {
        uint16_t k = (head + PS_BEAT_MAX - 1 - i) % PS_BEAT_MAX;
        uint32_t age = now - xT[k];
        if (age / 10000UL == b) { tmp[cnt++] = xV[k]; cov += xDt[k]; }
      }
      bn[b] = cnt > 255 ? 255 : (uint8_t)cnt; bc[b] = cov > 65535UL ? 65535 : (uint16_t)cov;
      bx[b] = cnt ? (uint8_t)(medianOf(tmp, cnt) * 200.0f + 0.5f) : 0;
    }
  }
  void restore(bool haveRef, float refValue, bool onState, const uint8_t *bx, const uint8_t *bn, const uint16_t *bc, unsigned long nowL) {
    reset(); if (!haveRef || refValue < 1.0f) return;
    uint32_t now = (uint32_t)nowL;
    started = refSet = true; ref = refValue; startMs = lockMs = lastEvalMs = lastBeatMs = now; lastValidMs = nowL ? nowL : 1; on = onState;
    for (int b = PS_SNAP_BINS - 1; b >= 0; b--) {
      uint8_t c = bn[b]; if (!c) continue;
      for (uint8_t j = 1; j <= c; j++) pushX(now - (uint32_t)(b + 1) * 10000UL + (uint32_t)j * 10000UL / c, bx[b] / 200.0f, (uint16_t)(bc[b] / c));
    }
  }
};

// ============================ 10 s window check ============================
// Orphanidou et al. (2015): a 10 s window is usable if HR (from kept beats) is
// 40-180 bpm and no gap between kept beats is over 3 s. Max/min interval ratio rule
// NOT used (it would reject real irregular rhythm). Unusable -> counts as not clean.
struct WindowSqi {
  unsigned long start = 0, lastBeat = 0, first = 0, last = 0, maxGap = 0;
  uint16_t n = 0; bool usable = true; float hr = 0;
  void reset() { start = lastBeat = first = last = maxGap = 0; n = 0; usable = true; hr = 0; }
  void onBeat(unsigned long t) {
    if (lastBeat && t - lastBeat > maxGap) maxGap = t - lastBeat;
    if (n == 0) first = t;
    last = t; n++; lastBeat = t;
  }
  // returns true when a window was just judged
  bool tick(unsigned long now) {
    if (!start) { start = now ? now : 1; return false; }
    if (now - start < SQI_WIN_MS) return false;
    unsigned long tail = !lastBeat ? SQI_WIN_MS : ((long)(now - lastBeat) > 0 ? now - lastBeat : 0);   // beat stamps can be a few ms ahead
    if (tail > maxGap) maxGap = tail;
    hr = (n >= 2 && last > first) ? 60000.0f * (n - 1) / (float)(last - first) : 0.0f;
    usable = n >= 2 && hr >= SQI_HR_MIN && hr <= SQI_HR_MAX && maxGap <= SQI_MAX_GAP_MS;
    start = now; n = 0; maxGap = 0; first = last = 0;
    return true;
  }
};

// ============================ Low perfusion ===============================
// Warning only (Stage 2). PI below LOWPERF_FRAC x the PI at T0 for holdMs while beats
// are still clear -> on; back above LOWPERF_CLEAR_FRAC x for holdMs -> off.
struct LowPerfTracker {
  float ref = 0; bool on = false; unsigned long lowSince = 0, okSince = 0;
  void reset() { ref = 0; on = false; lowSince = okSince = 0; }
  void setRef(float pi) { ref = pi; on = false; lowSince = okSince = 0; }
  void update(bool active, bool beatsClear, float pi, unsigned long now, unsigned long holdMs) {
    if (!active || ref <= 0.0f || !beatsClear) { lowSince = 0; okSince = 0; return; }
    if (pi < LOWPERF_FRAC * ref) { okSince = 0; if (!lowSince) lowSince = now ? now : 1; if (!on && now - lowSince >= holdMs) on = true; }
    else if (pi > LOWPERF_CLEAR_FRAC * ref) { lowSince = 0; if (!okSince) okSince = now ? now : 1; if (on && now - okSince >= holdMs) on = false; }
    else { lowSince = 0; okSince = 0; }
  }
};

// ============================ USB power sense =============================
// Debounced "is USB power present". lost = gone for lossMs; back = present for backMs.
// Starts as present, so the first reading after boot never raises the alarm by itself.
struct UsbSense {
  bool present = true;           // debounced state
  bool raw = true;
  unsigned long sinceMs = 0;     // when the raw reading last changed
  void reset(bool nowPresent, unsigned long now) { present = raw = nowPresent; sinceMs = now; }
  void update(bool rawPresent, unsigned long now, unsigned long lossMs, unsigned long backMs) {
    if (rawPresent != raw) { raw = rawPresent; sinceMs = now; }
    unsigned long need = raw ? backMs : lossMs;
    if (raw != present && now - sinceMs >= need) present = raw;
  }
  bool lost() const { return !present; }
};

// ============================ Alarm gate ==================================
// One per alarm (L3, technical). Rings while the condition is true. A dismiss
// silences it for a cooldown; when the cooldown ends it rings again if the
// condition is still true. The cooldown also covers the condition clearing and
// coming back, so a flapping signal cannot ring during it.
struct AlarmGate {
  bool active = false;           // condition true now
  bool ringing = false;          // flashing + beeping
  bool justRang = false;         // started ringing in this update()
  bool silenced = false;         // dismissed; cooldown running or just ended
  unsigned long ringStartMs = 0, silentUntilMs = 0;
  void reset() { active = ringing = justRang = silenced = false; ringStartMs = silentUntilMs = 0; }
  bool coolingDown(unsigned long now) const { return silenced && (long)(now - silentUntilMs) < 0; }
  unsigned long cooldownLeftMs(unsigned long now) const { return coolingDown(now) ? silentUntilMs - now : 0; }
  void update(bool cond, unsigned long now) {
    justRang = false;
    active = cond;
    if (!cond) { ringing = false; return; }
    if (coolingDown(now)) return;
    silenced = false;
    if (!ringing) { ringing = true; justRang = true; ringStartMs = now; }
  }
  bool dismiss(unsigned long now, unsigned long cooldownMs) {
    if (!ringing) return false;
    ringing = false; silenced = true; silentUntilMs = now + cooldownMs;
    return true;
  }
  // flash / beep phase, locked to the moment it started ringing
  bool phaseOn(unsigned long now, uint16_t onMs, uint16_t offMs) const {
    return ringing && (now - ringStartMs) % ((unsigned long)onMs + offMs) < onMs;
  }
};

// ============================ SIGNAL POOR =================================
// Stage 2: set when for poorMs there was no clean signal OR no valid RBV window.
// Clears after SIGNAL_POOR_CLEAR_MS of clean signal plus a recent RBV window.
struct SignalPoorTracker {
  bool poor = false, justSet = false, justCleared = false;
  unsigned long lastCleanMs = 0, cleanSinceMs = 0, refValidMs = 0;
  void start(unsigned long t0) { poor = justSet = justCleared = false; lastCleanMs = t0; cleanSinceMs = 0; refValidMs = t0; }
  void reset() { start(0); }
  void update(unsigned long now, bool stage2, bool cleanNow, unsigned long lastValidWinMs, bool rbvRecentOk, unsigned long poorMs) {
    justSet = justCleared = false;
    if (!stage2) { poor = false; return; }
    if (cleanNow) { lastCleanMs = now; if (cleanSinceMs == 0) cleanSinceMs = now; }
    else cleanSinceMs = 0;
    unsigned long lastWin = lastValidWinMs ? lastValidWinMs : refValidMs;
    if (!poor) {
      if ((long)(now - lastCleanMs) >= (long)poorMs || (long)(now - lastWin) >= (long)poorMs) { poor = true; justSet = true; }
    } else if (cleanNow && cleanSinceMs != 0 && now - cleanSinceMs >= SIGNAL_POOR_CLEAR_MS && rbvRecentOk &&
               (long)(now - lastWin) < (long)poorMs) {
      poor = false; justCleared = true; lastCleanMs = now;
      if (!lastValidWinMs) refValidMs = now;
    }
  }
};

// ============================ NO PULSE ====================================
// Contact OK but pulse size below OCCLUSION_AMP_FLOOR counts (or OCCLUSION_PI_FLOOR %
// of the light level) for OCCLUSION_CHECK_MS, counted from when it went low.
struct NoPulseTracker {
  unsigned long lowSinceMs = 0;
  bool low = false;
  void reset() { low = false; lowSinceMs = 0; }
  bool update(bool fingerOn, float amp, unsigned long now, float dc = 0.0f) {
    float floorAmp = OCCLUSION_PI_FLOOR * 0.01f * dc;
    if (floorAmp < OCCLUSION_AMP_FLOOR) floorAmp = OCCLUSION_AMP_FLOOR;
    if (!fingerOn || amp >= floorAmp) { low = false; return false; }
    if (!low) { low = true; lowSinceMs = now; }
    return now - lowSinceMs > OCCLUSION_CHECK_MS;
  }
};

// ============================ Buzzer patterns =============================
// Active buzzer: on / off only. count 0 = repeat until stop().
struct BeepPattern { uint16_t onMs, offMs; uint8_t count; };
static const BeepPattern PAT_STARTUP = { 100, 0, 1 };
static const BeepPattern PAT_REMIND  = { 150, 150, 2 };   // T0 reminder: two short beeps
static const BeepPattern PAT_L3      = { BEEP_L3_ON_MS, BEEP_L3_OFF_MS, 0 };
static const BeepPattern PAT_TECH    = { BEEP_TECH_ON_MS, BEEP_TECH_OFF_MS, 0 };

struct BeepPlayer {     // non-blocking: start(), then poll on(now)
  BeepPattern pat = { 0, 0, 0 };
  unsigned long startMs = 0;
  bool running = false;
  void start(const BeepPattern &p, unsigned long now) { pat = p; startMs = now; running = true; }
  void stop() { running = false; }
  bool busy() const { return running; }
  bool same(const BeepPattern &p) const { return running && p.onMs == pat.onMs && p.offMs == pat.offMs && p.count == pat.count; }
  bool on(unsigned long now) {
    if (!running) return false;
    unsigned long el = now - startMs, period = (unsigned long)pat.onMs + pat.offMs;
    if (period == 0) { running = false; return false; }
    if (pat.count && el >= period * pat.count - pat.offMs) { running = false; return false; }
    return el % period < pat.onMs;
  }
};

// ============================ Screen strings ==============================
// At most 20 characters (one line of 12-px text on the 240-px screen), plain ASCII.
// %u is replaced by numbers of up to 3 digits. Indonesian is a draft for a native speaker to check.
#define UI_COLS 20
#define UI_STRING_LIST(X) \
  X(S_L3_TITLE,     "L3 ALERT",                "PERINGATAN L3") \
  X(S_L3_CHECK,     "CHECK PATIENT",           "CEK PASIEN") \
  X(S_TECH_TITLE,   "CHECK SENSOR",            "CEK SENSOR") \
  X(S_TECH_BTN,     "CHECK BUTTON",            "CEK TOMBOL") \
  X(S_BTN_STUCK,    "BUTTON STUCK",            "TOMBOL MACET") \
  X(S_BTN_RELEASE,  "RELEASE THE BUTTON",      "LEPASKAN TOMBOL") \
  X(S_HOLD_DISMISS, "HOLD 2s: DISMISS",        "TAHAN 2d: MATIKAN") \
  X(S_REL_DISMISS,  "RELEASE: DISMISS",        "LEPAS: MATIKAN") \
  X(S_L3_SILENT,    "L3 SILENT %u MIN",        "L3 DIAM %u MNT") \
  X(S_TECH_SILENT,  "SENSOR SILENT %um",    "SENSOR DIAM %u MNT") \
  X(S_BASELINE_FMT, "BASE %u/%us",             "AWAL %u/%ud") \
  X(S_READY,        "READY",                   "SIAP") \
  X(S_PRESS_START,  "HOLD 1s: PUMP START",     "TAHAN 1d MULAI POMPA") \
  X(S_KEEP_STILL,   "KEEP HAND STILL",         "TAHAN TANGAN DIAM") \
  X(S_FINGER_OFF,   "FINGER OFF",              "JARI TERLEPAS") \
  X(S_PRESS_LIGHTER,"PRESS LIGHTER",           "KURANGI TEKANAN") \
  X(S_NO_PULSE,     "NO PULSE",                "NADI TAK TERBACA") \
  X(S_SENSOR_ERR,   "SENSOR ERROR",            "SENSOR GANGGUAN") \
  X(S_SIGNAL_POOR,  "SIGNAL POOR",             "SINYAL BURUK") \
  X(S_SIGNAL_OK,    "SIGNAL OK",               "SINYAL BAIK") \
  X(S_HAND_MOVING,  "HAND MOVING",             "TANGAN BERGERAK") \
  X(S_MON_PAUSED,   "MONITORING PAUSED",       "PEMANTAUAN JEDA") \
  X(S_T0_ARMED,     "T0 ARMED",                "T0 SIAP") \
  X(S_Q_NEW,        "NEW PATIENT?",            "PASIEN BARU?") \
  X(S_DBL_YES,      "DOUBLE-CLICK: YES",       "KLIK 2X: YA") \
  X(S_WAIT_NO,      "WAIT: CANCEL",            "TUNGGU: BATAL") \
  X(S_PWR_ALARM,    "POWER LOST",              "DAYA TERPUTUS") \
  X(S_ON_BATT,      "ON BATTERY",              "PAKAI BATERAI") \
  X(S_PLUG_IN,      "PLUG USB CABLE BACK",     "SAMBUNG KABEL USB") \
  X(S_Q_SHUT,       "SHUT DOWN?",              "MATIKAN?") \
  X(S_SHUT_AGAIN,   "HOLD 6s AGAIN",           "TAHAN 6d LAGI") \
  X(S_REL_SHUT,     "RELEASE: SHUT DOWN?",     "LEPAS: MATIKAN?") \
  X(S_SHUT_NO,      "WAIT = CANCEL",           "TUNGGU = BATAL") \
  X(S_CANCELLED,    "CANCELLED",               "DIBATALKAN") \
  X(S_NEW_DONE,     "NEW PATIENT STARTED",     "PASIEN BARU DIMULAI") \
  X(S_HOLD_NEW,     "HOLD 3s: NEW PATIENT",    "TAHAN 3d PASIEN BARU") \
  X(S_REL_NEW,      "RELEASE, DBL-CLICK",      "LEPAS, LALU KLIK 2X") \
  X(S_REL_START,    "RELEASE: PUMP START",     "LEPAS: POMPA MULAI") \
  X(S_REL_ARM,      "RELEASE: ARM T0",         "LEPAS: SIAPKAN T0") \
  X(S_ROTATED,      "SCREEN ROTATED",          "LAYAR DIPUTAR") \
  X(S_READY_DIAL,   "READY FOR DIALYSIS",      "SIAP DIALISIS") \
  X(S_AUTO_T0,      "AUTO T0 STARTED",         "T0 OTOMATIS MULAI") \
  X(S_AUTO_FIX,     "AUTO T0: HOLD 1s FIX",    "T0 AUTO: TAHAN 1d") \
  X(S_Q_END,        "END SESSION?",            "AKHIRI SESI?") \
  X(S_ENDED,        "SESSION ENDED",           "SESI SELESAI") \
  X(S_HOLD_END,     "HOLD 3s: END SESSION",    "TAHAN 3d AKHIRI SESI") \
  X(S_IRREG,        "IRREGULAR RHYTHM",        "IRAMA TAK TERATUR") \
  X(S_LOW_PERF,     "LOW PERFUSION",           "PERFUSI RENDAH") \
  X(S_CHECK_PT,     "CHECK PATIENT",           "CEK PASIEN") \
  X(S_WARM_HAND,    "WARM HAND?",              "HANGATKAN TANGAN?") \
  X(S_RESTARTED,    "RESTARTED - RESUMED",     "RESTART - LANJUT") \
  X(S_PWR_LOST,     "POWER WAS LOST",          "DAYA SEMPAT PUTUS") \
  X(S_TIMING_OFF,   "TIMING MAY BE OFF",       "WAKTU MUNGKIN SALAH") \
  X(S_DEV_FAULT,    "DEVICE FAULT",            "PERANGKAT GANGGUAN") \
  X(S_RESTART_LOOP, "RESTARTING TOO OFTEN",    "SERING RESTART") \
  X(S_BEATS,        "CLEAN BEATS",             "DETAK BERSIH") \
  X(S_PUMP_Q,       "PUMP STARTED?",           "POMPA SUDAH MULAI?") \
  X(S_LANG_NAME,    "ENGLISH",                 "BAHASA INDONESIA") \
  X(S_HR,           "HR",                      "NADI") \
  X(S_PULSE_SIZE,   "PULSE",                   "DENYUT") \
  X(S_STG_BASE,     "BASELINE",                "AWAL") \
  X(S_STG_WAIT,     "WAIT T0",                 "TUNGGU T0") \
  X(S_STG_MON,      "MONITOR",                 "PANTAU")

enum UiStr : uint8_t {
#define X(id, en, idn) id,
  UI_STRING_LIST(X)
#undef X
  UI_STR_COUNT
};
static const char *const UI_TEXT_EN[UI_STR_COUNT] = {
#define X(id, en, idn) en,
  UI_STRING_LIST(X)
#undef X
};
static const char *const UI_TEXT_ID[UI_STR_COUNT] = {
#define X(id, en, idn) idn,
  UI_STRING_LIST(X)
#undef X
};
extern uint8_t g_uiLang;   // 0 English, 1 Bahasa Indonesia (defined in idh_bracelet.ino)
static inline const char *uiText(UiStr id) { return g_uiLang == 1 ? UI_TEXT_ID[id] : UI_TEXT_EN[id]; }
