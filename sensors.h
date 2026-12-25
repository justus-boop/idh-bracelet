#pragma once
// ---------------------------------------------------------------------------
// sensors.h -- MAX30102 finger PPG (beats, HR, PI, PVi, SDNN) and the
// BMI160 accelerometer "hand moving" flag.
//
//   PI   = pulse amplitude (peak to trough) / DC light level x 100
//   PVi  = (PImax - PImin) / PImax x 100 in 10 s windows, median over 60 s
//   SDNN over the last 5 min (HRV_WINDOW_MS) of kept beat intervals, see HrvWindow in logic.h
//   PVi and SDNN get no new data while setQualityGate(false) (IRREGULAR RHYTHM / LOW PERFUSION)
//
// Signal path: raw IR at 100 sps -> 0.5-5 Hz Butterworth bandpass -> peak
// detector with an adaptive threshold -> interval gate -> PI / PVi / HRV.
// Every sample gets a sample-clock time (10 ms apart), so loop() delays cannot
// move beat times. HOST_TEST compiles out the hardware so host_tests/ can run it.
// ---------------------------------------------------------------------------
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "logic.h"
#ifndef HOST_TEST
#include <Wire.h>
#include <MAX30105.h>   // SparkFun MAX3010x library (header name is MAX30105.h)
#endif

// ============================ Bandpass filter ===============================
// One 2nd-order IIR section. High-pass 0.5 Hz + low-pass 5 Hz at 100 sps
// (Butterworth, RBJ cookbook coefficients) = the pulse band.
struct Biquad {
  float b0, b1, b2, a1, a2;
  float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  float process(float x) {
    float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1; x1 = x; y2 = y1; y1 = y;
    return y;
  }
  void reset() { x1 = x2 = y1 = y2 = 0; }
  // Start as if the input had been x0 forever. Used for the high-pass on contact:
  // a plain reset turns the ~60000-count IR level into a huge fake "beat".
  void prime(float x0) {
    float d = 1.0f + a1 + a2;
    float y = d != 0.0f ? x0 * (b0 + b1 + b2) / d : 0.0f;
    x1 = x2 = x0; y1 = y2 = y;
  }
};
inline Biquad highpass05Hz() { Biquad f; f.b0 = 0.978030f; f.b1 = -1.956061f; f.b2 = 0.978030f; f.a1 = -1.955578f; f.a2 = 0.956544f; return f; }
inline Biquad lowpass5Hz()   { Biquad f; f.b0 = 0.020083f; f.b1 = 0.040167f;  f.b2 = 0.020083f; f.a1 = -1.561018f; f.a2 = 0.641352f; return f; }

// small helper: median of n floats (sorts a copy in place)
inline float medianSorted(float *v, int n) {
  for (int a = 1; a < n; a++) { float x = v[a]; int b = a - 1; while (b >= 0 && v[b] > x) { v[b + 1] = v[b]; b--; } v[b + 1] = x; }
  return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

// ============================ PPGFinger =====================================
// ---- per-pulse keep / discard decision (testable on its own) ----
enum MoveClass : uint8_t { MOV_STILL = 0, MOV_MOVING, MOV_HEAVY };
enum PulseDecision : uint8_t { PD_DISCARD = 0, PD_KEEP, PD_KEEP_UPDATE, PD_KEEP_ODD };
inline PulseDecision decidePulse(MoveClass mov, bool jump, bool haveShape, bool tplReady, float r) {
  if (mov == MOV_HEAVY || jump) return PD_DISCARD;
  if (mov == MOV_MOVING) return (haveShape && tplReady && r >= TPL_CORR_MIN) ? PD_KEEP : PD_DISCARD;
  if (!haveShape) return PD_KEEP;                       // still, shape unknown: keep, no update
  if (!tplReady) return PD_KEEP_UPDATE;                 // still, template being built
  return r >= TPL_CORR_MIN ? PD_KEEP_UPDATE : PD_KEEP_ODD;
}
// mean 0, unit length; false if flat
inline bool normalise(float *x) {
  float m = 0; for (uint8_t i = 0; i < TPL_LEN; i++) m += x[i]; m /= TPL_LEN;
  float nn = 0; for (uint8_t i = 0; i < TPL_LEN; i++) { x[i] -= m; nn += x[i] * x[i]; }
  nn = sqrtf(nn); if (nn < 1e-6f) return false;
  for (uint8_t i = 0; i < TPL_LEN; i++) x[i] /= nn;
  return true;
}

class PPGFinger {
public:
  bool begin();        // false if the MAX30102 does not answer (tries I2C bus recovery, 3 attempts)
  void update();       // call every loop(); drains every pending FIFO sample
  // Shared with the host tests: n (red, IR) pairs read at nowMs, oldest first.
  void ingestSamples(const long *red, const long *ir, int n, unsigned long nowMs);

  bool sensorOk() const { return _sensorOk; }
  bool fingerPresent() const { return _fingerPresent; }
  long rawIR() const { return _lastRawIR; }
  long rawRed() const { return _lastRawRed; }
  float dcBaseline() const { return _dcIR; }
  float typicalAmp() const { return _typicalAmp; }
  unsigned long beatCount() const { return _beatCount; }
  unsigned long lastBeatTimeMs() const { return _lastBeatMs; }
  uint8_t validBeats() const { return _ibiCount; }
  bool readyForBaseline() const { return _ibiCount >= cfgBaselineMinBeats(); }

  float bpm() const { return _bpm; }
  float currentPI() const { return _currentPI; }
  // AC (filtered peak to trough) of each kept beat, oldest first; read by loop() for L3 pulse size
  bool takeBeatAC(unsigned long &t, float &ac) {
    if (_bacCount == 0) return false;
    uint8_t tail = (_bacHead + BAC_LEN - _bacCount) % BAC_LEN;
    t = _bacT[tail]; ac = _bacV[tail]; _bacCount--; return true;
  }
  // MAX30102 die temperature, read now and then (serial only, cold hand check)
  float dieTempC() const { return _dieTempC; }
  void pollTemperature();
  float currentPVi() const { return _currentPVi; }
  // SDNN over the last 5 min; hrvValid() says whether the recording is long and complete enough
  float hrvSDNN() const { return _hrv.sdnn; }
  bool hrvValid() const { return _hrv.valid; }
  float hrvCover() const { return _hrv.cover; }
  // false while IRREGULAR RHYTHM or LOW PERFUSION shows: no new PVi / SDNN data, PVi window emptied
  void setQualityGate(bool ok) { _qualityOk = ok; if (!ok) clearPviWindow(); }
  // a warning that switches PVi/SDNN off was already true for a while: drop data from `since` on
  void dropRecent(unsigned long since) { _hrv.dropSince(since); clearPviWindow(); }
  void clearPviWindow() { _piHistCount = _piHistHead = 0; _currentPVi = 0; _pviLastValidMs = 0; }

  // Each (red, IR) pair with its time, the beat count, and ok = finger on, not
  // blanked, not settling. Read by loop() for the RBV estimator and raw capture.
  struct RbvPair { long red; long ir; unsigned long t; unsigned long beats; bool ok; };
  bool takeRBVSample(RbvPair &p) {
    if (_ringCount == 0) return false;
    p = _ring[_ringTail]; _ringTail = (_ringTail + 1) % RING_LEN; _ringCount--; return true;
  }
  uint32_t rbvRingOverflows() const { return _ringOverflows; }

  // Stage 1 flag: PI <= THRESH_PPI_MAX, or SDNN (5 min) <= THRESH_HRV_SDNN_MIN when sdnnUsable
  // (valid and not switched off). Without a usable SDNN the flag rests on PI alone.
  void captureBaselineFlag(bool sdnnUsable) {
    _baselineSdnnOk = sdnnUsable;
    _baselineHighRisk = (_currentPI <= THRESH_PPI_MAX) || (sdnnUsable && _hrv.sdnn <= THRESH_HRV_SDNN_MIN);
    _baselineCaptured = true;
  }
  bool baselineCaptured() const { return _baselineCaptured; }
  bool baselineHighRisk() const { return _baselineHighRisk; }
  bool baselineSdnnOk() const { return _baselineSdnnOk; }

  bool pviValid(unsigned long nowMs) const {
    if (!_fingerPresent || !_cleanNow || _pviLastValidMs == 0) return false;
    unsigned long age = nowMs > _pviLastValidMs ? nowMs - _pviLastValidMs : 0;
    return age <= 2UL * cfgPviSubwindowMs();
  }

  void resetHistory();       // new finger placement in Stage 1: forget beats, keep the baseline
  void clearBaseline() {     // new patient (also forgets the pulse-shape template)
    resetTemplate();
    _baselineCaptured = _baselineHighRisk = _baselineSdnnOk = false; _hrv.reset();
  }

  // Clean = finger on, not blanked, a clean beat within CLEAN_GAP_MS.
  bool cleanNow() const { return _cleanNow; }
  unsigned long cleanForMs() const {
    if (_lastCleanBeatMs == 0) return 0;
    unsigned long m = millis();
    return m > _lastDisturbMs ? m - _lastDisturbMs : 0;
  }
  bool motionBlanked() const { return (long)(millis() - _motionUntilMs) < 0; }
  bool settling() const { return _fingerPresent && _dcInit && (long)(millis() - _settleUntilMs) < 0; }
  bool pulseCheckActive() const { return _fingerPresent && _dcInit && !settling() && !motionBlanked(); }
  // Accelerometer says the hand is moving: blank beats until untilMs (millis).
  void setExternalMotionUntil(unsigned long untilMs) { _extMotionUntilMs = untilMs; _extMotionSet = true; }
  // accelerometer working: it decides what counts as movement, so the sensitive
  // light-level rule (jump > MOTION_DEV_FRAC of the level) is switched off
  void setImuActive(bool on) { _imuActive = on; }
  // Accelerometer says the hand is moving (but not extreme): until untilMs every beat
  // must match the pulse-shape template, otherwise it is discarded and blanked briefly.
  void setShapeCheckUntil(unsigned long untilMs) { _shapeCheckUntilMs = untilMs; _shapeCheckSet = true; }
  bool shapeTemplateReady() const { return _tmplReady; }
  float lastShapeCorr() const { return _lastCorr; }     // r of the last pulse (1.0 before the template exists)
  uint32_t shapeRejects() const { return _shapeRejects; }
  uint32_t oddPulses() const { return _oddCount; }      // still-hand pulses kept but flagged as odd shape
  void resetTemplate() { _tmplReady = false; _tmplInitN = 0; for (uint8_t i = 0; i < TPL_LEN; i++) _tmplSum[i] = 0; _prevFootIdx = 0; _haveFoot = false; }
  // every interval between two accepted beats (after warm-up, not spanning a movement),
  // BEFORE the plausibility gate: the irregular-rhythm check needs the irregular ones too
  bool takeRawIbi(float &ibi) {
    if (_rawIbiCount == 0) return false;
    ibi = _rawIbi[_rawIbiTail]; _rawIbiTail = (_rawIbiTail + 1) % RAW_IBI_Q; _rawIbiCount--; return true;
  }
  // saved session: put back the Stage 1 result after a restart
  void restoreBaseline(bool highRisk) { _baselineCaptured = true; _baselineHighRisk = highRisk; }

private:
  bool _sensorOk = false, _fingerPresent = false, _dcInit = false, _cleanNow = false;
  long _lastRawIR = 0, _lastRawRed = 0;
  unsigned long _lastDataMs = 0, _lastPollMs = 0;
  uint8_t _zeroReads = 0;
  static const uint8_t SENSOR_DEAD_READS = 20;   // ~5 s of empty reads = sensor lost

  static const uint8_t RING_LEN = 32;
  RbvPair _ring[RING_LEN];
  uint8_t _ringHead = 0, _ringTail = 0, _ringCount = 0;
  uint32_t _ringOverflows = 0;

  double _sampleF = 0.0; bool _clkInit = false;   // sample clock
  unsigned long nextStamp(unsigned long nowMs, int samplesStillQueued);
  void deadRead();

  // detector
  Biquad _hp = highpass05Hz(), _lp = lowpass5Hz();
  float _dcIR = 0, _acFiltered = 0, _acPeakVal = 0, _acTroughVal = 0, _typicalAmp = 3.0f;
  bool _rising = false;
  unsigned long _risingStartMs = 0, _acPeakMs = 0, _lastBeatMs = 0, _beatCount = 0, _lastStallResetMs = 0;
  static const unsigned long RISING_TIMEOUT_MS = 3000UL;
  unsigned long _contactMs = 0, _settleUntilMs = 0;
  float _warmPrevIbi = 0;
  static const uint16_t AC_HIST_LEN = 80;          // 800 ms of filtered samples: pulse foot + shape window
  static const unsigned long FOOT_WINDOW_MS = 300UL;
  float _acHist[AC_HIST_LEN] = {0};
  uint16_t _acHistHead = 0;

  // motion
  unsigned long _motionUntilMs = 0, _motionStartMs = 0, _extMotionUntilMs = 0;
  bool _extMotionSet = false, _skipNextIbi = false, _imuActive = false;
  // pulse-shape template: each pulse onset to onset, resampled to TPL_LEN points, mean 0, unit length
  unsigned long _shapeCheckUntilMs = 0; bool _shapeCheckSet = false;
  float _tmpl[TPL_LEN] = {0}, _tmplSum[TPL_LEN] = {0}; bool _tmplReady = false; uint8_t _tmplInitN = 0;
  float _lastCorr = 1.0f; uint32_t _shapeRejects = 0, _oddCount = 0;
  static const uint16_t PH_LEN = 256;              // 2.56 s of filtered samples, absolute index
  float _ph[PH_LEN] = {0}; uint32_t _sampIdx = 0, _acPeakIdx = 0, _prevFootIdx = 0; bool _haveFoot = false;
  uint32_t footIdx() const;                        // lowest point in the 300 ms before the peak
  bool pulseShape(uint32_t from, uint32_t to, float *x) const;
  static const uint8_t RAW_IBI_Q = 8;
  float _rawIbi[RAW_IBI_Q]; uint8_t _rawIbiHead = 0, _rawIbiTail = 0, _rawIbiCount = 0;
  uint8_t _ampSettleBeats = 0;
  unsigned long _lastCleanBeatMs = 0, _lastDisturbMs = 0;

  // PI (average of last 8 beats), PVi history, IBIs
  static const uint8_t PI_BEAT_BUF_LEN = 8;
  float _piBeatBuf[PI_BEAT_BUF_LEN] = {0};
  uint8_t _piBeatCount = 0, _piBeatHead = 0;
  float _currentPI = 0;
  static const uint8_t BAC_LEN = 16;
  unsigned long _bacT[BAC_LEN]; float _bacV[BAC_LEN]; uint8_t _bacHead = 0, _bacCount = 0;
  float _dieTempC = 0;
  static const uint16_t PVI_BUF_LEN = 200;
  struct PISample { unsigned long t; float pi; };
  PISample _piHist[PVI_BUF_LEN];
  uint16_t _piHistHead = 0, _piHistCount = 0;
  float _currentPVi = 0;
  unsigned long _pviLastValidMs = 0;
  float _ibiBuf[HRV_BUFFER_LEN];
  uint8_t _ibiHead = 0, _ibiCount = 0, _ibiRejectStreak = 0;
  float _rejectedIbis[IBI_REJECT_RESET_COUNT] = {0};
  float _bpm = 0;
  HrvWindow _hrv;                       // 5 min SDNN
  bool _qualityOk = true;               // false: IRREGULAR RHYTHM / LOW PERFUSION showing
  unsigned long _secondLastMs = 0;

  // baseline flag (L1)
  bool _baselineCaptured = false, _baselineHighRisk = false, _baselineSdnnOk = false;

  void processSample(long irValue, unsigned long t);
  void primeDetector(long irValue, unsigned long now);
  void registerBeat(unsigned long now, float acAmplitude, float piAmplitude);
  float footToPeak(unsigned long now, float fallback) const;
  float medianIbi() const;
  void pushPI(float pi);
  void pushPVi(unsigned long now, float pi);
  void pushIBI(unsigned long now, float ibiMs);
  void secondTick(unsigned long t);
};

// ---------------------------------------------------------------- hardware
#ifndef HOST_TEST
static MAX30105 particleSensor;
static bool wireStarted = false;

// Free a stuck I2C bus: the sensor is not reset with the ESP32 and can hold SDA
// low mid-byte. Up to 9 SCL pulses, then a STOP.
static void i2cBusRecover() {
  pinMode(PIN_SDA, INPUT_PULLUP); pinMode(PIN_SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  if (digitalRead(PIN_SDA) == HIGH) return;
  digitalWrite(PIN_SCL, HIGH); pinMode(PIN_SCL, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9 && digitalRead(PIN_SDA) == LOW; i++) {
    digitalWrite(PIN_SCL, LOW); delayMicroseconds(5); digitalWrite(PIN_SCL, HIGH); delayMicroseconds(5);
  }
  digitalWrite(PIN_SDA, LOW); pinMode(PIN_SDA, OUTPUT_OPEN_DRAIN); delayMicroseconds(5);
  digitalWrite(PIN_SCL, HIGH); delayMicroseconds(5); digitalWrite(PIN_SDA, HIGH); delayMicroseconds(5);
  pinMode(PIN_SDA, INPUT_PULLUP); pinMode(PIN_SCL, INPUT_PULLUP);
}

inline bool PPGFinger::begin() {
  _sensorOk = false; _clkInit = false;
  _ringHead = _ringTail = _ringCount = 0;
  bool found = false;
  for (int attempt = 0; attempt < 3 && !found; attempt++) {
    if (wireStarted) { Wire.end(); wireStarted = false; }
    i2cBusRecover();
    Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(I2C_HZ); wireStarted = true;
    found = particleSensor.begin(Wire, I2C_SPEED_STANDARD);
    if (!found) delay(50);
  }
  if (!found) return false;
  // brightness, averaging 1 (true 100 sps), ledMode 2 = red + IR, 100 sps, 411 us, ADC range 16384
  particleSensor.setup(LED_BRIGHTNESS, 1, 2, 100, 411, 16384);
  _sensorOk = true; _lastDataMs = millis();
  return true;
}

inline void PPGFinger::update() {
  if (!_sensorOk) return;
  unsigned long now = millis();
  if (now - _lastPollMs < 10UL) return;       // FIFO holds 32 samples (320 ms)
  _lastPollMs = now;
  // check() moves pending FIFO bytes into the library's 4-slot buffer.
  long red[32], ir[32]; int n = 0;
  particleSensor.check();
  while (particleSensor.available() && n < 32) {
    red[n] = (long)particleSensor.getFIFORed(); ir[n] = (long)particleSensor.getFIFOIR();
    particleSensor.nextSample(); n++;
  }
  if (n == 0) {                                 // one dead read per 250 ms without data
    if (now - _lastDataMs >= 250UL) { _lastDataMs = now; deadRead(); }
    return;
  }
  _lastDataMs = now;
  ingestSamples(red, ir, n, now);
}
#endif

// ---------------------------------------------------------------- processing
// 20 empty / zero reads in a row = the sensor (not the finger) is gone.
inline void PPGFinger::deadRead() {
  if (++_zeroReads >= SENSOR_DEAD_READS) {
    _sensorOk = _fingerPresent = _dcInit = _cleanNow = _clkInit = false;
    _zeroReads = 0;
  }
}

// Each sample is 10 ms after the last. The newest queued sample should be about
// nowMs old; within 200 ms the clock is nudged toward that (max 1 ms per sample),
// beyond 200 ms it re-syncs.
inline unsigned long PPGFinger::nextStamp(unsigned long nowMs, int samplesStillQueued) {
  double target = (double)nowMs - 10.0 * samplesStillQueued;
  if (!_clkInit) { _sampleF = target; _clkInit = true; return (unsigned long)(_sampleF + 0.5); }
  double d = target - (_sampleF + 10.0);
  if (d > 200.0 || d < -200.0) _sampleF = target;
  else { double adj = 0.01 * d; if (adj > 1.0) adj = 1.0; if (adj < -1.0) adj = -1.0; _sampleF += 10.0 + adj; }
  return (unsigned long)(_sampleF + 0.5);
}

inline void PPGFinger::ingestSamples(const long *red, const long *ir, int n, unsigned long nowMs) {
  for (int i = 0; i < n; i++) {
    unsigned long t = nextStamp(nowMs, n - 1 - i);
    if (ir[i] == 0) { deadRead(); if (!_sensorOk) return; continue; }
    _zeroReads = 0;
    _lastRawRed = red[i];
    processSample(ir[i], t);
    if (_ringCount == RING_LEN) { _ringTail = (_ringTail + 1) % RING_LEN; _ringCount--; _ringOverflows++; }
    bool ok = _fingerPresent && (long)(t - _motionUntilMs) >= 0 && (long)(t - _settleUntilMs) >= 0;
    _ring[_ringHead] = { red[i], ir[i], t, _beatCount, ok };
    _ringHead = (_ringHead + 1) % RING_LEN; _ringCount++;
    secondTick(t);
  }
}

inline void PPGFinger::primeDetector(long irValue, unsigned long now) {
  _hp.prime((float)irValue); _lp.reset();
  _acFiltered = _acPeakVal = _acTroughVal = 0.0f;
  _rising = false; _risingStartMs = now;
  _ampSettleBeats = 0; _typicalAmp = 3.0f; _lastStallResetMs = now;
  _haveFoot = false;                             // next pulse shape starts at the next onset
}

inline void PPGFinger::processSample(long irValue, unsigned long now) {
  _lastRawIR = irValue;
  // finger on/off with hysteresis
  if (!_fingerPresent && irValue > FINGER_PRESENT_IR_THRESHOLD_ON) _fingerPresent = true;
  else if (_fingerPresent && irValue < FINGER_PRESENT_IR_THRESHOLD_OFF) _fingerPresent = false;
  if (!_fingerPresent) { _dcInit = false; _lastDisturbMs = now; _cleanNow = false; return; }

  if (!_dcInit) {                                // finger just landed
    _dcIR = (float)irValue; _contactMs = now; _settleUntilMs = now + CONTACT_SETTLE_MS;
    _warmPrevIbi = 0.0f; _dcInit = true;
    primeDetector(irValue, now);
    return;
  }

  // DC level (PI denominator only). Tracks fast while settling or blanked so it
  // has caught up with a new light level when blanking ends.
  bool settlingNow = (long)(now - _settleUntilMs) < 0;
  bool blankedNow = (long)(now - _motionUntilMs) < 0;
  _dcIR += ((settlingNow || blankedNow) ? DC_ALPHA_FAST : DC_ALPHA) * ((float)irValue - _dcIR);

  // ---- motion blanking ----
  float dev = fabsf((float)irValue - _dcIR);
  if (settlingNow && dev > MOTION_DEV_FRAC * _dcIR) {
    // finger still landing: keep the detector primed, extend settling to 1 s after the
    // last jump (max CONTACT_SETTLE_MAX_MS after contact)
    primeDetector(irValue, now);
    _skipNextIbi = true; _warmPrevIbi = 0.0f;
    unsigned long ext = now + 1000UL, cap = _contactMs + CONTACT_SETTLE_MAX_MS;
    if ((long)(ext - _settleUntilMs) > 0) _settleUntilMs = ext;
    if ((long)(_settleUntilMs - cap) > 0) _settleUntilMs = cap;
    _lastDisturbMs = now; _cleanNow = false;
    return;
  }
  // light-based triggers (off while settling): jump > 4 % of the level, or > 3x a real beat size
  bool ampIsPulse = _typicalAmp >= OCCLUSION_PI_FLOOR * 0.01f * _dcIR;
  bool moving = !settlingNow && ((!_imuActive && dev > MOTION_DEV_FRAC * _dcIR) ||
                (_ampSettleBeats >= MOTION_SETTLE_BEATS && ampIsPulse && dev / _typicalAmp > MOTION_X_AMP));
  if (moving) {
    if (!blankedNow) { _skipNextIbi = true; _motionStartMs = now; }
    _motionUntilMs = now + MOTION_BLANK_MS; blankedNow = true;
  }
  // accelerometer trigger (also restarts the safety-valve clock: real movement is never cut short)
  if (_extMotionSet && (long)(now - _extMotionUntilMs) < 0) {
    if (!blankedNow) _skipNextIbi = true;
    _motionStartMs = now;
    if ((long)(_extMotionUntilMs - _motionUntilMs) > 0) _motionUntilMs = _extMotionUntilMs;
    blankedNow = true;
  }
  // safety valve: blanked too long in one go -> stop and re-learn the beat size
  if (blankedNow && now - _motionStartMs > MOTION_MAX_BLANK_MS) { _motionUntilMs = now; blankedNow = false; _ampSettleBeats = 0; }

  if (blankedNow || settlingNow || _lastCleanBeatMs == 0 || now - _lastCleanBeatMs > CLEAN_GAP_MS) { _lastDisturbMs = now; _cleanNow = false; }
  else _cleanNow = true;

  // ---- bandpass; IR dips on each beat, so negate to make beats point up ----
  _acFiltered = _lp.process(-_hp.process((float)irValue));
  _acHist[_acHistHead] = _acFiltered; _acHistHead = (_acHistHead + 1) % AC_HIST_LEN;
  _ph[_sampIdx % PH_LEN] = _acFiltered; _sampIdx++;

  // stall recovery: no beat for STALL_TIMEOUT_MS with contact -> reset the peak detector
  // (rate-limited; _lastBeatMs is left alone so the next interval is still real)
  if (_lastBeatMs != 0 && !blankedNow && now - _lastBeatMs > STALL_TIMEOUT_MS && now - _lastStallResetMs > STALL_TIMEOUT_MS) {
    _lastStallResetMs = now; _typicalAmp = 3.0f; _ampSettleBeats = 0;
    _acPeakVal = _acTroughVal = _acFiltered; _rising = false; _risingStartMs = now;
  }

  // ---- peak detector: rise, then a fall of 25 % of the typical beat = one beat ----
  if (_acFiltered > _acPeakVal) {
    if (!_rising) { _acTroughVal = _acPeakVal; _risingStartMs = now; }   // trough of this beat
    _acPeakVal = _acFiltered; _acPeakMs = now; _acPeakIdx = _sampIdx - 1; _rising = true;
  } else if (_rising && _acPeakVal - _acFiltered > 0.25f * _typicalAmp) {
    float amp = _acPeakVal - _acTroughVal;
    float med = medianIbi();
    // a too-early AND small peak is a bump inside the pulse; after warm-up any peak
    // under half the typical size is ignored too
    bool spurious = med > 0.0f && _lastBeatMs != 0 && (float)(now - _lastBeatMs) < IBI_GATE_LO * med &&
                    amp < SPURIOUS_AMP_FRAC * _typicalAmp;
    if (_beatCount > cfgWarmupBeats() && amp < MIN_BEAT_AMP_FRAC * _typicalAmp) spurious = true;
    if (amp > 0.0f && now - _lastBeatMs >= BEAT_REFRACTORY_MS && !blankedNow && !spurious) {
      // ---- pulse shape: this pulse = previous onset to this onset, compared with the template ----
      uint32_t foot = footIdx();
      float x[TPL_LEN];
      bool haveShape = _haveFoot && pulseShape(_prevFootIdx, foot, x);
      _prevFootIdx = foot; _haveFoot = true;
      float r = 1.0f;
      if (haveShape && _tmplReady) { r = 0.0f; for (uint8_t i = 0; i < TPL_LEN; i++) r += x[i] * _tmpl[i]; }
      _lastCorr = r;
      bool moving = _shapeCheckSet && (long)(now - _shapeCheckUntilMs) < 0;
      PulseDecision d = decidePulse(moving ? MOV_MOVING : MOV_STILL, false, haveShape, _tmplReady, r);
      if (d == PD_DISCARD) {
        _shapeRejects++; _skipNextIbi = true;
        _motionUntilMs = now + SHAPE_BAD_BLANK_MS; _motionStartMs = now; _lastDisturbMs = now; _cleanNow = false;
        _lastBeatMs = now;
      } else {
        if (d == PD_KEEP_ODD) _oddCount++;
        unsigned long cleanBefore = _lastCleanBeatMs;
        registerBeat(now, amp, footToPeak(now, amp));
        _lastBeatMs = now;
        bool clean = _lastCleanBeatMs != cleanBefore;            // interval passed the beat filter
        if (d == PD_KEEP_UPDATE && clean && haveShape) {
          if (!_tmplReady) {                                     // first TPL_INIT_BEATS clean still beats
            for (uint8_t i = 0; i < TPL_LEN; i++) _tmplSum[i] += x[i];
            if (++_tmplInitN >= TPL_INIT_BEATS) { for (uint8_t i = 0; i < TPL_LEN; i++) _tmpl[i] = _tmplSum[i]; normalise(_tmpl); _tmplReady = true; }
          } else {                                               // running average follows the patient
            for (uint8_t i = 0; i < TPL_LEN; i++) _tmpl[i] += TPL_UPDATE_W * (x[i] - _tmpl[i]);
            normalise(_tmpl);
          }
        }
      }
    }
    _rising = false; _acPeakVal = _acFiltered;
  } else if (_rising && now - _risingStartMs > RISING_TIMEOUT_MS) {
    _acPeakVal = _acFiltered; _risingStartMs = now; _rising = false;   // rising forever: re-anchor
  } else if (!_rising && _acFiltered < _acPeakVal) {
    _acPeakVal = _acFiltered;                                          // follow the signal down to the trough
  }
}

// Pulse onset: lowest filtered sample in the 300 ms before the peak (absolute index).
inline uint32_t PPGFinger::footIdx() const {
  uint32_t lo = _acPeakIdx >= FOOT_WINDOW_MS / 10UL ? _acPeakIdx - FOOT_WINDOW_MS / 10UL : 0;
  if (_sampIdx - lo > PH_LEN) lo = _sampIdx - PH_LEN;
  uint32_t best = _acPeakIdx; float bv = 1e9f;
  for (uint32_t i = lo; i <= _acPeakIdx && i < _sampIdx; i++) { float v = _ph[i % PH_LEN]; if (v < bv) { bv = v; best = i; } }
  return best;
}

// Samples [from, to] resampled to TPL_LEN points (linear), mean removed, unit length.
// false if the pulse is too short / long or no longer in the history.
inline bool PPGFinger::pulseShape(uint32_t from, uint32_t to, float *x) const {
  if (to <= from) return false;
  uint32_t len = to - from;
  if (len < PULSE_MIN_SAMP || len > PULSE_MAX_SAMP || _sampIdx - from > PH_LEN) return false;
  for (uint8_t i = 0; i < TPL_LEN; i++) {
    float pos = (float)i * len / (TPL_LEN - 1);
    uint32_t k = (uint32_t)pos; float f = pos - k;
    float a = _ph[(from + k) % PH_LEN], b = k < len ? _ph[(from + k + 1) % PH_LEN] : a;
    x[i] = a + f * (b - a);
  }
  return normalise(x);
}

// PVi amplitude: peak minus the pulse foot (lowest point in the 300 ms before the
// peak); less affected by breathing-related baseline wander than peak-to-trough.
inline float PPGFinger::footToPeak(unsigned long now, float fallback) const {
  uint16_t from = (uint16_t)((now - _acPeakMs) / 10UL);        // samples since the peak
  uint16_t to = from + (uint16_t)(FOOT_WINDOW_MS / 10UL);
  if (to >= AC_HIST_LEN) to = AC_HIST_LEN - 1;
  if (from >= to) return fallback;
  float foot = 1e9f;
  for (uint16_t i = from; i <= to; i++) foot = fminf(foot, _acHist[(_acHistHead + AC_HIST_LEN - 1 - i) % AC_HIST_LEN]);
  float amp = _acPeakVal - foot;
  return amp > 0.0f ? amp : fallback;
}

inline void PPGFinger::registerBeat(unsigned long now, float acAmplitude, float piAmplitude) {
  _beatCount++;
  _typicalAmp += 0.2f * (acAmplitude - _typicalAmp);     // adaptive threshold, always blended
  if (_typicalAmp < 3.0f) _typicalAmp = 3.0f;
  if (_ampSettleBeats < 255) _ampSettleBeats++;

  bool skip = _skipNextIbi; _skipNextIbi = false;        // interval spans a movement
  unsigned long ibi = _lastBeatMs != 0 ? now - _lastBeatMs : 0;

  // warm-up: BPM only, once two intervals agree within 20 %; nothing into PI/PVi/HRV
  if (_beatCount <= cfgWarmupBeats()) {
    if (skip || ibi < IBI_MIN_MS || ibi > IBI_MAX_MS) { _warmPrevIbi = 0.0f; return; }
    float fi = (float)ibi;
    if (_warmPrevIbi > 0.0f && fi >= 0.8f * _warmPrevIbi && fi <= 1.25f * _warmPrevIbi)
      _bpm = _bpm < 1.0f ? 120000.0f / (fi + _warmPrevIbi) : _bpm + BPM_EMA_ALPHA * (60000.0f / fi - _bpm);
    _warmPrevIbi = fi;
    return;
  }

  bool cleanBeat = false;
  if (_lastBeatMs != 0 && !skip && ibi >= IBI_MIN_MS && ibi <= IBI_MAX_MS) {
    if (_rawIbiCount == RAW_IBI_Q) { _rawIbiTail = (_rawIbiTail + 1) % RAW_IBI_Q; _rawIbiCount--; }
    _rawIbi[_rawIbiHead] = (float)ibi; _rawIbiHead = (_rawIbiHead + 1) % RAW_IBI_Q; _rawIbiCount++;
    // interval gate: within [0.7, 1.5] x median of recent intervals (or 0.5-2x the last one early on)
    bool plausible = true;
    float med = medianIbi();
    if (med > 0.0f) plausible = ibi >= med * IBI_GATE_LO && ibi <= med * IBI_GATE_HI;
    else if (_ibiCount > 0) {
      float last = _ibiBuf[(_ibiHead + HRV_BUFFER_LEN - 1) % HRV_BUFFER_LEN];
      plausible = ibi >= last * 0.5f && ibi <= last * 2.0f;
    }
    if (!plausible) {
      // several rejected intervals in a row that agree with each other: the reference is wrong
      _rejectedIbis[_ibiRejectStreak % IBI_REJECT_RESET_COUNT] = (float)ibi;
      if (++_ibiRejectStreak >= IBI_REJECT_RESET_COUNT) {
        float lo = _rejectedIbis[0], hi = _rejectedIbis[0];
        for (uint8_t k = 1; k < IBI_REJECT_RESET_COUNT; k++) { lo = fminf(lo, _rejectedIbis[k]); hi = fmaxf(hi, _rejectedIbis[k]); }
        if (hi <= lo * IBI_REJECT_RESET_SPREAD) { _ibiCount = 0; _ibiHead = 0; _bpm = 0.0f; plausible = true; }
        _ibiRejectStreak = 0;
      }
    } else _ibiRejectStreak = 0;
    if (plausible) {
      cleanBeat = true;
      pushIBI(now, (float)ibi);
      float inst = 60000.0f / (float)ibi;
      _bpm = _bpm < 1.0f ? inst : _bpm + BPM_EMA_ALPHA * (inst - _bpm);
    }
  }
  if (cleanBeat) {
    _lastCleanBeatMs = now;
    if (acAmplitude > 0.0f) {
      _bacT[_bacHead] = now; _bacV[_bacHead] = acAmplitude; _bacHead = (_bacHead + 1) % BAC_LEN;
      if (_bacCount < BAC_LEN) _bacCount++;
    }
    if (_dcIR > 1.0f) {
      pushPI(acAmplitude / _dcIR * 100.0f);               // displayed / baseline PI
      if (_qualityOk) pushPVi(now, piAmplitude / _dcIR * 100.0f);   // per-beat foot-to-peak PI; not while PVi is off
    }
  }
}

inline void PPGFinger::pollTemperature() {
#ifndef HOST_TEST
  if (_sensorOk) _dieTempC = particleSensor.readTemperature();
#endif
}

inline void PPGFinger::pushPI(float pi) {
  _piBeatBuf[_piBeatHead] = pi; _piBeatHead = (_piBeatHead + 1) % PI_BEAT_BUF_LEN;
  if (_piBeatCount < PI_BEAT_BUF_LEN) _piBeatCount++;
  float s = 0; for (uint8_t i = 0; i < _piBeatCount; i++) s += _piBeatBuf[i];
  _currentPI = s / _piBeatCount;
}

// PVi: split the last window into 10 s sub-windows (newest first), (max-min)/max
// in each with enough beats, report the median.
inline void PPGFinger::pushPVi(unsigned long now, float pi) {
  _piHist[_piHistHead] = { now, pi }; _piHistHead = (_piHistHead + 1) % PVI_BUF_LEN;
  if (_piHistCount < PVI_BUF_LEN) _piHistCount++;
  const unsigned long subMs = cfgPviSubwindowMs();
  uint8_t NW = (uint8_t)(cfgPviWindowMs() / subMs); if (NW > PVI_MAX_SUBWINDOWS) NW = PVI_MAX_SUBWINDOWS;
  float wMax[PVI_MAX_SUBWINDOWS], wMin[PVI_MAX_SUBWINDOWS]; uint8_t wCnt[PVI_MAX_SUBWINDOWS];
  for (uint8_t k = 0; k < NW; k++) { wMax[k] = -1e9f; wMin[k] = 1e9f; wCnt[k] = 0; }
  for (uint16_t i = 0; i < _piHistCount; i++) {
    const PISample &s = _piHist[(_piHistHead + PVI_BUF_LEN - 1 - i) % PVI_BUF_LEN];
    unsigned long age = now - s.t;
    if (age >= (unsigned long)NW * subMs) break;
    uint8_t k = (uint8_t)(age / subMs);
    wMax[k] = fmaxf(wMax[k], s.pi); wMin[k] = fminf(wMin[k], s.pi); wCnt[k]++;
  }
  float vals[PVI_MAX_SUBWINDOWS]; int n = 0;
  for (uint8_t k = 0; k < NW; k++)
    if (wCnt[k] >= PVI_MIN_BEATS_PER_WINDOW && wMax[k] > 0.01f) vals[n++] = (wMax[k] - wMin[k]) / wMax[k] * 100.0f;
  if (n < (NW + 1) / 2) return;                          // needs at least half of the sub-windows
  _pviLastValidMs = now;
  _currentPVi = medianSorted(vals, n);
}

inline void PPGFinger::pushIBI(unsigned long now, float ibiMs) {
  _ibiBuf[_ibiHead] = ibiMs; _ibiHead = (_ibiHead + 1) % HRV_BUFFER_LEN;
  if (_ibiCount < HRV_BUFFER_LEN) _ibiCount++;
  if (_qualityOk) _hrv.push(now, ibiMs);            // SDNN window: not while SDNN is off
}

inline float PPGFinger::medianIbi() const {
  if (_ibiCount < 3) return 0.0f;
  uint8_t n = _ibiCount < IBI_MEDIAN_N ? _ibiCount : IBI_MEDIAN_N;
  float v[IBI_MEDIAN_N];
  for (uint8_t i = 0; i < n; i++) v[i] = _ibiBuf[(_ibiHead + HRV_BUFFER_LEN - 1 - i) % HRV_BUFFER_LEN];
  return medianSorted(v, n);
}

inline void PPGFinger::resetHistory() {
  _beatCount = 0; _lastBeatMs = 0;
  _piBeatCount = _piBeatHead = 0; _currentPI = 0;
  _piHistCount = _piHistHead = 0; _currentPVi = 0;
  _ibiCount = _ibiHead = 0; _bpm = 0; _hrv.reset();
  _ibiRejectStreak = 0; _lastCleanBeatMs = 0; _cleanNow = false;
  _pviLastValidMs = 0; _warmPrevIbi = 0;
}

// once a second (sample clock): refresh the 5 min SDNN
inline void PPGFinger::secondTick(unsigned long t) {
  if (_secondLastMs != 0 && t - _secondLastMs < 1000UL) return;
  _secondLastMs = t;
  _hrv.update(t, cfgHrvWindowMs(), HRV_MIN_COVER);
}

// ============================ BMI160 accelerometer ==========================
// Minimal driver: chip ID 0xD1, accelerometer normal mode, 50 Hz, +/-2 g.
#ifndef HOST_TEST
class Bmi160 {
public:
  bool begin(uint8_t addr, bool softReset) {
    _addr = addr; _ok = false;
    uint8_t id = 0;
    if (!readRegs(0x00, &id, 1)) { _chipId = 0; return false; }
    _chipId = id;
    if (id != 0xD1) return false;
    if (softReset) { writeReg(0x7E, 0xB6); delay(20); }
    if (!writeReg(0x40, 0x27) || !writeReg(0x41, 0x03) || !writeReg(0x7E, 0x11)) return false;   // ACC_CONF 50 Hz, RANGE 2 g, CMD acc normal
    delay(10);
    uint8_t pmu = 0;
    if (!readRegs(0x03, &pmu, 1)) return false;
    _ok = ((pmu >> 4) & 0x03) == 0x01;
    return _ok;
  }
  bool readAccel(float &ax, float &ay, float &az) {
    uint8_t b[6];
    if (!readRegs(0x12, b, 6)) return false;
    ax = (int16_t)((uint16_t)b[1] << 8 | b[0]) / 16384.0f;
    ay = (int16_t)((uint16_t)b[3] << 8 | b[2]) / 16384.0f;
    az = (int16_t)((uint16_t)b[5] << 8 | b[4]) / 16384.0f;
    return true;
  }
  bool ok() const { return _ok; }
  void markLost() { _ok = false; }
  uint8_t chipId() const { return _chipId; }
  uint8_t addr() const { return _addr; }
  bool wrongChip() const { return _chipId != 0 && _chipId != 0xD1; }
private:
  bool writeReg(uint8_t reg, uint8_t val) { Wire.beginTransmission(_addr); Wire.write(reg); Wire.write(val); return Wire.endTransmission() == 0; }
  bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
    Wire.beginTransmission(_addr); Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint16_t)_addr, (size_t)n, true) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
    return true;
  }
  uint8_t _addr = IMU_ADDR, _chipId = 0;
  bool _ok = false;
};
#endif

// Moving = acceleration minus its slow per-axis average (gravity + orientation)
// above thrMg; catches both movement and wrist turns. Held for holdMs.
class ImuMotion {
public:
  // Movement level = size of the acceleration with gravity removed (gravity = slow
  // average, time constant tauMs), averaged over the last avgMs. Rough movement =
  // that average above thrMg; small movement below it is allowed.
  void reset() { _init = false; _hasOver = false; _lastOverMs = 0; _n = 0; _head = 0; _avgMg = 0.0f; }
  void update(float ax, float ay, float az, unsigned long nowMs, float thrMg, unsigned long tauMs, unsigned long avgMs = IMU_AVG_MS) {
    if (!_init) { _bx = ax; _by = ay; _bz = az; _lastMs = nowMs; _init = true; return; }
    float dt = (float)(nowMs - _lastMs); _lastMs = nowMs;
    if (dt < 1.0f) dt = 1.0f;
    if (dt > 500.0f) dt = 500.0f;
    float a = dt / ((float)tauMs + dt);
    float rx = ax - _bx, ry = ay - _by, rz = az - _bz;
    _bx += a * rx; _by += a * ry; _bz += a * rz;
    float mg = 1000.0f * sqrtf(rx * rx + ry * ry + rz * rz);
    _t[_head] = nowMs; _m[_head] = mg; _head = (_head + 1) % N; if (_n < N) _n++;
    float sum = 0.0f; uint8_t k = 0;
    for (uint8_t i = 0; i < _n; i++) { uint8_t j = (_head + N - 1 - i) % N; if (nowMs - _t[j] >= avgMs) break; sum += _m[j]; k++; }
    _avgMg = k ? sum / k : 0.0f;
    if (_avgMg > thrMg) { _lastOverMs = nowMs; _hasOver = true; }
  }
  float levelMg() const { return _avgMg; }
  bool moving(unsigned long nowMs, unsigned long holdMs) const { return _hasOver && nowMs - _lastOverMs < holdMs; }
  unsigned long movingUntil(unsigned long holdMs) const { return _lastOverMs + holdMs; }
private:
  bool _init = false, _hasOver = false;
  float _bx = 0, _by = 0, _bz = 0;
  unsigned long _lastMs = 0, _lastOverMs = 0;
  static const uint8_t N = 64;            // > 1 s of samples at 50 Hz
  unsigned long _t[N] = {0}; float _m[N] = {0}; uint8_t _n = 0, _head = 0; float _avgMg = 0.0f;
};
