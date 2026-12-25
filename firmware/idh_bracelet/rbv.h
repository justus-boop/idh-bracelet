#pragma once
// ---------------------------------------------------------------------------
// rbv.h -- relative blood volume (RBV) from finger red/IR PPG.
// Validation note: on the Abuzairi training data the Hb model did no better than
// predicting a constant (see training/train_results.txt).
//
//   (red, IR) at 100 Hz -> average by 4 (25 Hz, the training data rate) ->
//   125-sample (5 s) windows -> 8 features -> ridge model -> Hb (g/dL)
//   Hb0   = median window Hb over RBV_BASELINE_MS after T0
//   RBV % = Hb0 / Hb(t) x 100, Hb(t) = median of the last 12 windows
//   rate  = least-squares slope of RBV over 20 min (%/h)
//   L3    = rate < -6.5 %/h AND RBV <= 99 % for 5 min (same time to clear)
// ---------------------------------------------------------------------------
#include <Arduino.h>
#include <math.h>
#include "config.h"

// ---- Hb model: replace this block with the output of training/train_hb_model.py ----
// Trained 2026-10-16 on Abuzairi 2023 (Mendeley xdrwrh9zbk), 68 subjects, 363 windows.
// Subject-level CV (g/dL): mean baseline MAE 1.451; this model (F2 ridge) MAE 1.468.
#define HB_MODEL_NAME "F2 ridge"
#define HB_MODEL_FEATURE_SET 2
#define HB_MODEL_CV_MAE 1.468f
#define HB_MODEL_BASELINE_MAE 1.451f
#define HB_MODEL_WITHIN_SD 0.055f
#define HB_FS_HZ 25.0f
#define HB_WINDOW_SAMPLES 125
#define HB_NFEAT 8
// feature order: skew_dr, kurt_dr, skew_di, kurt_di, mean_r/mean_i, acdc_r, acdc_i, R
static const float HB_SCALER_MEAN[HB_NFEAT] = {0.00340587246, -0.777288835, 0.0241515602, -0.701461329, 1.15326471, 0.00375169264, 0.00178380179, 2.07646858};
static const float HB_SCALER_SD[HB_NFEAT] = {0.310139321, 0.405450036, 0.318150073, 0.414143013, 0.101291659, 0.0019951014, 0.000911538584, 0.366156582};
static const float HB_COEF[HB_NFEAT] = {0.0645987732, 0.0100676641, 0.0345243834, 0.0312551119, -0.0651544776, -0.0620838653, -0.045026078, -0.0296911037};
static const float HB_INTERCEPT = 12.8190083f;
// ---- end of model block ----

// ---------------------------------------------------------------------------
// Features. Must match train_hb_model.py exactly:
//   skew = m3 / m2^1.5, kurtosis = m4 / m2^2 - 3 (biased, as scipy)
//   Set 1: mean, skew, kurt of raw red and IR
//   Set 2: skew, kurt of linearly detrended red / IR, mean_r / mean_i,
//          AC/DC of red and IR (AC = std of the detrended window), R = acdc_r / acdc_i
// ---------------------------------------------------------------------------
static inline void rbvMoments(const double *x, int n, double &mean, double &sd, double &sk, double &ku) {
  double s = 0; for (int i = 0; i < n; i++) s += x[i];
  mean = s / n;
  double m2 = 0, m3 = 0, m4 = 0;
  for (int i = 0; i < n; i++) { double d = x[i] - mean, d2 = d * d; m2 += d2; m3 += d2 * d; m4 += d2 * d2; }
  m2 /= n; m3 /= n; m4 /= n;
  sd = sqrt(m2);
  if (m2 > 1e-12) { sk = m3 / (m2 * sqrt(m2)); ku = m4 / (m2 * m2) - 3.0; } else { sk = 0; ku = 0; }
}

static inline void rbvDetrend(double *x, int n) {
  double mean = 0; for (int i = 0; i < n; i++) mean += x[i]; mean /= n;
  double tmid = (n - 1) / 2.0, stt = 0, stx = 0;
  for (int i = 0; i < n; i++) { double t = i - tmid; stt += t * t; stx += t * (x[i] - mean); }
  double b = stx / stt;
  for (int i = 0; i < n; i++) x[i] = x[i] - mean - b * (i - tmid);
}

// Feature vector for one window; false if degenerate (zero variance / zero DC).
inline bool rbvFeatures(const float *red, const float *ir, int n, float *out) {
  if (n < 8 || n > HB_WINDOW_SAMPLES) return false;
  double r[HB_WINDOW_SAMPLES], q[HB_WINDOW_SAMPLES];
  for (int i = 0; i < n; i++) { r[i] = red[i]; q[i] = ir[i]; }
  double mr, sr, skr, kur, mi, si, ski, kui;
  rbvMoments(r, n, mr, sr, skr, kur);
  rbvMoments(q, n, mi, si, ski, kui);
  if (mr < 1.0 || mi < 1.0) return false;
#if HB_MODEL_FEATURE_SET == 1
  out[0] = (float)mr; out[1] = (float)skr; out[2] = (float)kur;
  out[3] = (float)mi; out[4] = (float)ski; out[5] = (float)kui;
  return true;
#else
  rbvDetrend(r, n); rbvDetrend(q, n);
  double dmr, acr, dskr, dkur, dmi, aci, dski, dkui;
  rbvMoments(r, n, dmr, acr, dskr, dkur);
  rbvMoments(q, n, dmi, aci, dski, dkui);
  if (acr < 1e-9 || aci < 1e-9) return false;
  double ar = acr / mr, ai = aci / mi;
  out[0] = (float)dskr; out[1] = (float)dkur; out[2] = (float)dski; out[3] = (float)dkui;
  out[4] = (float)(mr / mi); out[5] = (float)ar; out[6] = (float)ai; out[7] = (float)(ar / ai);
  return true;
#endif
}

inline float rbvModel(const float *feat) {
  double y = HB_INTERCEPT;
  for (int i = 0; i < HB_NFEAT; i++) y += HB_COEF[i] * ((feat[i] - HB_SCALER_MEAN[i]) / HB_SCALER_SD[i]);
  return (float)y;
}

inline bool rbvPredictHb(const float *red, const float *ir, int n, float *hbOut) {
  float f[HB_NFEAT];
  if (!rbvFeatures(red, ir, n, f)) return false;
  *hbOut = rbvModel(f);
  return true;
}

// ---------------------------------------------------------------------------
enum RbvEvent : uint8_t { RBV_EVT_NONE = 0, RBV_EVT_BASE_LOCKED, RBV_EVT_L3_SET, RBV_EVT_L3_CLEAR };

// Saved session (flash): times are stored as ages in ms (how long ago), NO_AGE = unset.
struct RbvSnap {
  static const uint32_t NO_AGE = 0xFFFFFFFFUL;
  uint8_t active, hb0Locked, idh, baseN, smoothN;
  uint16_t ptN;
  uint32_t ageT0, ageLastPt, ageLastValid, ageBelow, ageAbove, ageNotReady;
  float hb0;
  float base[RBV_BASE_MAX];
  float smooth[RBV_SMOOTH_WINDOWS];
  uint32_t ptAge[RBV_POINTS_MAX];
  float ptV[RBV_POINTS_MAX];
};

class RBVEstimator {
public:
  void reset();                    // new session: forget Hb0, history, alert, simulation
  void start(unsigned long now);   // T0: start collecting for Hb0
  // every sensor sample; ok = finger on, not blanked, not saturated, no NO PULSE
  void pushSample(float red, float ir, bool ok, unsigned long beatCount, unsigned long now);
  void acceptHb(float hb, unsigned long now);   // one window's Hb (public for host tests)
  void tick(unsigned long now);                 // about once a second: Hb0 lock, RBV, rate, L3
  RbvEvent takeEvent() { RbvEvent e = _evt; _evt = RBV_EVT_NONE; return e; }

  // bench test of the alert path: 'v' lowers RBV by 1 point per press, 'V' clears
  void simStep()  { if (_simSteps < 50) _simSteps++; }
  void simClear() { _simSteps = 0; }
  uint8_t simSteps() const { return _simSteps; }
  bool simActive() const { return _simSteps != 0; }

  bool hb0Locked() const { return _hb0Locked; }
  float hb0() const { return _hb0; }
  bool hbReady() const { return _active && _hb0Locked && _smoothN >= cfgRbvSmoothMin(); }
  float hb() const { return _hbNow; }
  bool rbvReady() const { return hbReady(); }
  float rbv() const { return _rbvNow; }
  bool rateReady() const { return _rateReady; }
  float rate() const { return _rate; }           // %/h, negative = falling
  bool idhSoon() const { return _idh; }          // L3
  bool signalOk(unsigned long now) const { return _lastValidMs != 0 && now - _lastValidMs <= RBV_SIGNAL_OK_MS; }
  unsigned long lastValidMs() const { return _lastValidMs; }
  unsigned long validWindows() const { return _validTotal; }
  unsigned long discardedWindows() const { return _discardTotal; }
  uint8_t baseCount() const { return _baseN; }
  bool recentHb(uint8_t i, float &v) const {     // i-th newest window Hb
    if (i >= _smoothN) return false;
    v = _smooth[(_smoothHead + RBV_SMOOTH_WINDOWS - 1 - i) % RBV_SMOOTH_WINDOWS];
    return true;
  }
  bool waitingForBaseline(unsigned long now) const { return _active && !_hb0Locked && now - _t0 >= cfgRbvBaselineMs(); }

  // saved session
  void save(RbvSnap &s, unsigned long now) const {
    auto age = [now](unsigned long t) -> uint32_t { return t == 0 ? RbvSnap::NO_AGE : (uint32_t)(now - t); };
    s.active = _active; s.hb0Locked = _hb0Locked; s.idh = _idh; s.hb0 = _hb0;
    s.ageT0 = _active ? (uint32_t)(now - _t0) : RbvSnap::NO_AGE;
    s.ageLastPt = age(_lastPtMs); s.ageLastValid = age(_lastValidMs);
    s.ageBelow = age(_belowSince); s.ageAbove = age(_aboveSince); s.ageNotReady = age(_notReadySince);
    s.baseN = _baseN; for (uint8_t i = 0; i < _baseN; i++) s.base[i] = _base[(_baseHead + RBV_BASE_MAX - _baseN + i) % RBV_BASE_MAX];
    s.smoothN = _smoothN; for (uint8_t i = 0; i < _smoothN; i++) s.smooth[i] = _smooth[(_smoothHead + RBV_SMOOTH_WINDOWS - _smoothN + i) % RBV_SMOOTH_WINDOWS];
    s.ptN = _ptN;
    for (uint16_t i = 0; i < _ptN; i++) { const Pt &p = _pts[(_ptHead + RBV_POINTS_MAX - _ptN + i) % RBV_POINTS_MAX]; s.ptAge[i] = (uint32_t)(now - p.t); s.ptV[i] = p.v; }
  }
  void load(const RbvSnap &s, unsigned long now) {
    reset();
    auto at = [now](uint32_t a) -> unsigned long { if (a == RbvSnap::NO_AGE) return 0; unsigned long t = now - a; return t ? t : 1; };
    _active = s.active; _hb0Locked = s.hb0Locked; _idh = s.idh; _hb0 = s.hb0;
    _t0 = s.ageT0 == RbvSnap::NO_AGE ? now : now - s.ageT0;
    _lastPtMs = at(s.ageLastPt); _lastValidMs = at(s.ageLastValid);
    _belowSince = at(s.ageBelow); _aboveSince = at(s.ageAbove); _notReadySince = at(s.ageNotReady);
    _baseN = s.baseN > RBV_BASE_MAX ? RBV_BASE_MAX : s.baseN; for (uint8_t i = 0; i < _baseN; i++) _base[i] = s.base[i]; _baseHead = _baseN % RBV_BASE_MAX;
    _smoothN = s.smoothN > RBV_SMOOTH_WINDOWS ? RBV_SMOOTH_WINDOWS : s.smoothN; for (uint8_t i = 0; i < _smoothN; i++) _smooth[i] = s.smooth[i]; _smoothHead = _smoothN % RBV_SMOOTH_WINDOWS;
    _ptN = s.ptN > RBV_POINTS_MAX ? RBV_POINTS_MAX : s.ptN;
    for (uint16_t i = 0; i < _ptN; i++) { _pts[i].t = now - s.ptAge[i]; _pts[i].v = s.ptV[i]; }
    _ptHead = _ptN % RBV_POINTS_MAX;
    if (_hb0Locked && _smoothN) { _rbvNow = _hb0 / medianOf(_smooth, _smoothN) * 100.0f; _hbNow = _hb0 * 100.0f / _rbvNow; }
    computeRate(now);
  }

private:
  bool _active = false;
  unsigned long _t0 = 0;
  float _red[HB_WINDOW_SAMPLES], _ir[HB_WINDOW_SAMPLES];
  uint16_t _nFilled = 0;
  uint8_t _blockN = 0;
  uint32_t _blockRed = 0, _blockIr = 0;
  unsigned long _winStartMs = 0, _winBeatStart = 0;
  void dropWindow() { _nFilled = 0; _blockN = 0; _blockRed = 0; _blockIr = 0; }
  void finishWindow(unsigned long now, unsigned long beatCount);

  float _base[RBV_BASE_MAX];  uint8_t _baseN = 0, _baseHead = 0;
  float _smooth[RBV_SMOOTH_WINDOWS]; uint8_t _smoothN = 0, _smoothHead = 0;
  unsigned long _validTotal = 0, _discardTotal = 0, _lastValidMs = 0;
  bool _hb0Locked = false;
  float _hb0 = 0, _hbNow = 0, _rbvNow = 0;
  uint8_t _simSteps = 0;

  struct Pt { unsigned long t; float v; };
  Pt _pts[RBV_POINTS_MAX]; uint16_t _ptN = 0, _ptHead = 0;
  unsigned long _lastPtMs = 0;
  bool _rateReady = false; float _rate = 0;

  bool _idh = false;
  unsigned long _belowSince = 0, _aboveSince = 0, _notReadySince = 0;
  RbvEvent _evt = RBV_EVT_NONE;

  void computeRate(unsigned long now);
  static float medianOf(const float *a, uint8_t n) {
    float t[RBV_BASE_MAX];
    if (n == 0) return 0.0f;
    for (uint8_t i = 0; i < n; i++) t[i] = a[i];
    for (int i = 1; i < n; i++) { float v = t[i]; int j = i - 1; while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; } t[j + 1] = v; }
    return (n & 1) ? t[n / 2] : 0.5f * (t[n / 2 - 1] + t[n / 2]);
  }
};

inline void RBVEstimator::reset() {
  _active = false; _t0 = 0;
  dropWindow();
  _baseN = _baseHead = 0; _smoothN = _smoothHead = 0;
  _validTotal = _discardTotal = 0; _lastValidMs = 0;
  _hb0Locked = false; _hb0 = _hbNow = _rbvNow = 0;
  _simSteps = 0;
  _ptN = _ptHead = 0; _lastPtMs = 0;
  _rateReady = false; _rate = 0;
  _idh = false; _belowSince = _aboveSince = _notReadySince = 0;
  _evt = RBV_EVT_NONE;
}

inline void RBVEstimator::start(unsigned long now) { reset(); _active = true; _t0 = now; }

inline void RBVEstimator::pushSample(float red, float ir, bool ok, unsigned long beatCount, unsigned long now) {
  if (!_active) return;
  if (!ok) { dropWindow(); return; }          // any bad sample restarts the window
  if (_nFilled == 0 && _blockN == 0) { _winStartMs = now; _winBeatStart = beatCount; }
  _blockRed += (uint32_t)red; _blockIr += (uint32_t)ir;
  if (++_blockN < 4) return;
  _red[_nFilled] = _blockRed * 0.25f; _ir[_nFilled] = _blockIr * 0.25f;
  _blockN = 0; _blockRed = 0; _blockIr = 0;
  if (++_nFilled >= HB_WINDOW_SAMPLES) { finishWindow(now, beatCount); _nFilled = 0; }
}

inline void RBVEstimator::finishWindow(unsigned long now, unsigned long beatCount) {
  unsigned long span = now - _winStartMs, beats = beatCount - _winBeatStart;
  float hb;
  bool good = span >= RBV_WINDOW_MIN_MS && span <= RBV_WINDOW_MAX_MS && beats >= RBV_MIN_CLEAN_BEATS &&
              rbvPredictHb(_red, _ir, HB_WINDOW_SAMPLES, &hb) && hb >= RBV_HB_MIN && hb <= RBV_HB_MAX;
  if (!good) { _discardTotal++; return; }
  acceptHb(hb, now);
}

inline void RBVEstimator::acceptHb(float hb, unsigned long now) {
  _validTotal++; _lastValidMs = now;
  _smooth[_smoothHead] = hb; _smoothHead = (_smoothHead + 1) % RBV_SMOOTH_WINDOWS;
  if (_smoothN < RBV_SMOOTH_WINDOWS) _smoothN++;
  if (!_hb0Locked) {
    _base[_baseHead] = hb; _baseHead = (_baseHead + 1) % RBV_BASE_MAX;
    if (_baseN < RBV_BASE_MAX) _baseN++;
  }
}

inline void RBVEstimator::tick(unsigned long now) {
  if (!_active) return;
  if (!_hb0Locked && now - _t0 >= cfgRbvBaselineMs() && _baseN >= cfgRbvBaselineMinWin()) {
    _hb0 = medianOf(_base, _baseN); _hb0Locked = true; _evt = RBV_EVT_BASE_LOCKED;
  }
  if (!_hb0Locked) return;

  // RBV now (the 'v' simulation is applied here, on top of the model)
  if (_smoothN >= cfgRbvSmoothMin()) {
    _rbvNow = _hb0 / medianOf(_smooth, _smoothN) * 100.0f - (float)_simSteps;
    _hbNow = _hb0 * 100.0f / _rbvNow;
    if (signalOk(now) && now - _lastValidMs <= 10000UL && (_lastPtMs == 0 || now - _lastPtMs >= cfgRbvPointSpacingMs())) {
      _lastPtMs = now;
      _pts[_ptHead] = { now, _rbvNow }; _ptHead = (_ptHead + 1) % RBV_POINTS_MAX;
      if (_ptN < RBV_POINTS_MAX) _ptN++;
    }
  }
  computeRate(now);

  // L3: fast fall AND a real drop, held for the confirm time; "not ready" that long also clears it
  unsigned long conf = cfgRbvAlertConfirmMs();
  if (_rateReady) {
    _notReadySince = 0;
    if (_rate < -RBV_ALERT_RATE_PER_HR && _rbvNow <= 100.0f - RBV_ALERT_MIN_DROP) {
      _aboveSince = 0;
      if (_belowSince == 0) _belowSince = now;
      if (!_idh && now - _belowSince >= conf) { _idh = true; _evt = RBV_EVT_L3_SET; }
    } else {
      _belowSince = 0;
      if (_aboveSince == 0) _aboveSince = now;
      if (_idh && now - _aboveSince >= conf) { _idh = false; _evt = RBV_EVT_L3_CLEAR; }
    }
  } else {
    _belowSince = _aboveSince = 0;
    if (_notReadySince == 0) _notReadySince = now;
    if (_idh && now - _notReadySince >= conf) { _idh = false; _evt = RBV_EVT_L3_CLEAR; }
  }
}

// least-squares slope of the stored RBV points inside the rate window (%/h)
inline void RBVEstimator::computeRate(unsigned long now) {
  unsigned long win = cfgRbvRateWindowMs();
  _rateReady = false;
  double sx = 0, sy = 0, sxx = 0, sxy = 0; uint16_t n = 0;
  unsigned long tFirst = 0, tLast = 0;
  for (uint16_t k = 0; k < _ptN; k++) {
    const Pt &p = _pts[(_ptHead + RBV_POINTS_MAX - _ptN + k) % RBV_POINTS_MAX];
    if (now - p.t > win) continue;
    if (n == 0) tFirst = p.t;
    tLast = p.t; n++;
  }
  if (n == 0 || n < cfgRbvRateMinPoints() || (tLast - tFirst) * 2UL < win) return;
  for (uint16_t k = 0; k < _ptN; k++) {
    const Pt &p = _pts[(_ptHead + RBV_POINTS_MAX - _ptN + k) % RBV_POINTS_MAX];
    if (now - p.t > win) continue;
    double x = (double)(p.t - tFirst) / 3600000.0;
    sx += x; sy += p.v; sxx += x * x; sxy += x * p.v;
  }
  double den = n * sxx - sx * sx;
  if (den < 1e-12) return;
  _rate = (float)((n * sxy - sx * sy) / den);
  _rateReady = true;
}
