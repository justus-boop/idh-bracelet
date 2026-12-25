// ===========================================================================
// idh_bracelet -- standalone IDH early-warning bracelet (course / advisor demo)
//
// HARDWARE  Seeed XIAO ESP32C3, MAX30102 + BMI160 on the finger clip,
//           1.3 in ST7789 TFT (240 x 240, 7 pins, no CS), 3 V active buzzer
//           through an S8050, one button. USB powered.
// WIRING    (pins in config.h, all at 3.3 V)
//           D4 SDA, D5 SCL  -> MAX30102 + BMI160 (100 kHz)
//           D1 TFT SCL (clock), D2 TFT SDA (data), D3 TFT DC,
//           D0 TFT RES, TFT BLK unconnected (backlight on)
//           D3 button to GND (GPIO5: can wake the chip from shutdown), TFT DC = D7
//           D6 TFT BLK (backlight on/off; optional, set PIN_TFT_BLK -1 if not wired)
//           D8 USB sense: 5V pad -> 220 ohm -> D8 -> 330 ohm -> GND (optional)
//           LiPo on the BAT pads (the board charges it from USB)
//           D10 -> 330 ohm -> S8050 base; E to GND; C to buzzer -;
//           buzzer + to 3.3 V; 1N4148 across the buzzer, stripe to 3.3 V
//           BMI160: CS to 3.3 (I2C), SAO to GND (0x68; 0x69 also found)
// LIBRARIES "SparkFun MAX3010x Pulse and Proximity Sensor Library",
//           "Adafruit ST7735 and ST7789 Library", "Adafruit GFX Library".
//           Board "XIAO_ESP32C3", USB CDC On Boot: Enabled (required:
//           otherwise Serial uses GPIO20/21, where the TFT DC pin is).
// TABS      config.h (all settings) | sensors.h (PPG + accelerometer)
//           rbv.h (RBV estimate) | logic.h (button, alarms, screen text)
//
// SESSION   Stage 1 baseline (5 min = one SDNN recording, finger on) -> L1 if PI <= 1.8 or
//           SDNN (5 min) <= 24 -> READY (green pulse) -> nurse holds 1 s at pump start (T0;
//           AUTO T0 after 30 min, correctable for 15 min) -> Stage 2:
//           L2 if dPVi% > 23.53 (tracked every second, judged from T+60), L3 if the pulse size
//           (AC of each kept beat / median AC of the first 5 min after T0, 5 min median) falls
//           under 0.6 of that (0.65 if L1) - first possible 8 min after T0 - or RBV falls > 6.5 %/h.
// PVi/SDNN PVi reference = median of the first 120 valid PVi values after the finger goes on
//           (set during the baseline, not by the T0 button). SDNN = standard 5 min recording.
//           Both are OFF (shown as --, no data collected) while IRREGULAR RHYTHM or
//           LOW PERFUSION shows. Without a valid SDNN, L1 rests on PI alone.
// SCREEN    One page: L1 / L2 badges top right, HR large, PI / RBV, a small strip that
//           changes by stage (baseline: SDNN + clean beats; ready: SDNN + PVi;
//           monitoring: RBV rate + dPVi), prompt at the bottom.
//           L3: whole screen flashes red + short beeps until dismissed.
//           Technical problem (blue flash + long beeps): sensor lost, finger off,
//           pressing too hard or no pulse for 60 s (once a finger has been on this
//           session), SIGNAL POOR in Stage 2, or the button held down for 10 s.
//           Rough hand movement (accelerometer > 98 mg, 1 s average) pauses readings;
//           smaller movement is allowed.
//           A dismissed alarm stays silent for 10 min, then rings again if still true.
// BUTTON    hold 3 s, release, double-click: END SESSION (or NEW PATIENT once ended)
//           3 quick taps: turn screen 90 degrees | 5 quick taps: English / Bahasa Indonesia
// AMBER     IRREGULAR RHYTHM, LOW PERFUSION: amber border + bottom text, no sound
// SAFETY    hardware watchdog (8 s); session saved to flash every 60 s and at key events,
//           resumed after a restart (RESTARTED / POWER WAS LOST notice); 3 crash
//           restarts in a row -> DEVICE FAULT screen
//           READY but T0 not set: flashing prompt every 5 min (no beep)
//           hold 2 s during an alarm: dismiss
//           USB cable removed for 2 s: POWER LOST (blue flash, long beeps) until held 2 s; rings
//           again after 10 min if still unplugged; ends when the cable is back
//           SHUT DOWN: hold 6 s, release, hold 6 s again within 10 s (works during an alarm).
//           Screen off, saved session erased, deep sleep; the button starts it again
//           hold 1-3 s: arm T0 (baseline) / start T0 (waiting)
// SERIAL    115200, letter + Enter:
//           s end baseline early   c judge L2 now (as if T+60)   p = 1 s button hold
//           q halve the pulse size of new beats (L3 test, Stage 2)   Q clear
//           u pretend the USB cable is out / back   x = 2 s hold (dismiss)  l switch language  n new session
//           d demo mode on/off   r raw capture on/off   h RBV status   o rotate screen
//           e end session
//           v / V simulate RBV 1 point lower / clear
// OUTPUT    once a second:
//   t=..s beats=.. | BPM PI SDNN PVi dPVi% RBV rate | L1 L2 L3 TECH | ir red | stage (+ FINGER-OFF / SIM / DEMO)
//   Raw capture: "ms,red,ir" at 100 lines/s; the summary line keeps printing with "# " in front.
// ===========================================================================
#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <esp_arduino_version.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include "config.h"
#include "logic.h"
#include "sensors.h"
#include "rbv.h"

bool g_demoMode = DEMO_MODE_AT_BOOT;      // read by config.h
uint8_t g_uiLang = UI_LANG_ID;            // read by logic.h
static uint8_t g_rot = TFT_ROTATION;      // screen rotation 0-3, saved in flash
static bool rawStream = RAW_AT_BOOT;
static Preferences prefs;

// ---- session ----
static Stage stage = STAGE_1_BASELINE;
static unsigned long baselineStartMs = 0, stage2StartMs = 0;
static bool baselineTimerRunning = false, t0Armed = false;
static PulseSizeTracker pulse;            // L3 pulse size
static PviTracker pvi;                    // PVi reference + tracking + L2
static bool pviForceDue = false, gatePrev = true;   // 'c': judge L2 now | PVi/SDNN on in the last pass
static unsigned long lastTelemetryMs = 0, lastBaselineWarnMs = 0, lastRbvWaitMs = 0;
static bool autoT0 = false;               // T0 was started automatically
static unsigned long autoT0Ms = 0;
static IrregularDetector irr;             // amber IRREGULAR RHYTHM
static LowPerfTracker lowPerf;            // amber LOW PERFUSION
static WindowSqi sqiWin;                  // 10 s window check on kept beats
static unsigned long lastSqiBeats = 0;

// ---- watchdog / saved session ----
#define RTC_MAGIC 0x1D4B0C3AUL
RTC_NOINIT_ATTR static uint32_t rtcMagic, rtcCrashes;   // survive a restart, not a power cut
static bool deviceFault = false;          // too many crash restarts in a row
static unsigned long lastSnapMs = 0, noticeUntilMs = 0;
static UiStr noticeA = S_RESTARTED, noticeB = S_RESTARTED;
struct SessSnap {
  uint32_t magic; uint16_t ver, size;
  uint8_t stage, t0Armed, autoT0, refSet, l2On, l1High, fingerSeen, pulseRefSet, pulseOn;
  float baselinePVi, lowPerfRef, pulseRef;
  uint32_t ageT0, ageReady, ageAutoT0, l3SilentLeft, techSilentLeft;
  uint8_t psX[PS_SNAP_BINS], psN[PS_SNAP_BINS]; uint16_t psCov[PS_SNAP_BINS];   // pulse size history, 10 s bins, newest first
  RbvSnap rbv;
};
static SessSnap snap;                     // ~2 KB, kept off the stack
#define SNAP_MAGIC 0x53455353UL
#define SNAP_VER   4

// ---- sensors and alarms ----
static PPGFinger finger;
static RBVEstimator rbvEst;
static UsbSense usb;                          // USB power present (debounced)
static AlarmGate pwrGate;                     // USB cable removed: long beeps until dismissed (never reset by a session change)
static bool simUsbLost = false;               // serial 'u': pretend the cable is out
static AlarmGate l3Gate, techGate, btnGate;   // btnGate: button held too long (own gate: never silenced by a sensor dismiss)
static bool sessionFingerSeen = false;        // finger seen this session: finger-off alarms count from here
static SignalPoorTracker sigPoor;
static NoPulseTracker noPulse;
static ButtonFsm btnFsm;
static BeepPlayer beeper;                 // start-up beep only; alarms beep in step with the flash
static bool wasFingerPresent = false, faultTooHard = false, faultNoPulse = false;
static unsigned long lastPressureWarnMs = 0, faultSinceMs = 0;

// ---- accelerometer ----
#if IMU_ENABLED
static Bmi160 imu;
static ImuMotion imuMotion;
static bool imuGaveUp = false;            // another chip answers at IMU_ADDR
static unsigned long lastImuReadMs = 0, lastImuRetryMs = 0, lastImuHeavyMs = 0;
static bool imuHeavySeen = false;
static uint8_t imuFails = 0;
#endif

// ---- screen / button ----
#define SCR_W 240
#define SCR_H 240
static Adafruit_ST7789 tft(&SPI, PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
static GFXcanvas16 *canvas = nullptr;     // whole frame drawn here, then sent in strips
static int16_t pushRow = -1;              // next strip to send, -1 = frame sent
static unsigned long lastDrawMs = 0, toastUntilMs = 0;
static unsigned long readySinceMs = 0, nextRemindMs = 0;   // T0 reminder
static UiStr toastText = S_CANCELLED;
static bool btnRawLast = false, btnStable = false;
static unsigned long btnEdgeMs = 0, btnPressMs = 0;

static bool l1Flag() { return (stage == STAGE_WAIT_T0 || stage == STAGE_2_MONITORING) && finger.baselineHighRisk(); }
static bool l2Flag() { return stage == STAGE_2_MONITORING && pvi.l2On; }
// LOW PERFUSION counts while READY and in Stage 2 (reference PI is set at baseline lock / T0)
static bool lowPerfShown() { return (stage == STAGE_WAIT_T0 || stage == STAGE_2_MONITORING) && lowPerf.on; }
// PVi and SDNN are on only when neither IRREGULAR RHYTHM nor LOW PERFUSION is showing
static bool hrvPviOk() { return !irr.on && !lowPerfShown(); }
static bool sdnnShown() { return finger.hrvValid() && hrvPviOk() && finger.fingerPresent(); }
static bool pviShown() { return pvi.dValid() && hrvPviOk() && finger.fingerPresent(); }
static bool alarmRinging() { return l3Gate.ringing || techGate.ringing || btnGate.ringing || pwrGate.ringing; }
static bool t0FixOpen(unsigned long now) { return stage == STAGE_2_MONITORING && autoT0 && now - autoT0Ms < cfgT0FixMs(); }
static BtnContext btnContext() { BtnContext c; c.stage = stage; c.alarmRinging = alarmRinging(); c.t0Fix = t0FixOpen(millis()); return c; }

// ===========================================================================
// Buzzer: active buzzer switched by the S8050 (HIGH = on)
// ===========================================================================
static bool buzzCur = false;
static void buzzInit() { pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW); }
static void buzzSet(bool on) {
#if !BUZZER_ENABLED
  on = false;
#endif
  if (on == buzzCur) return;
  buzzCur = on;
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}

// ===========================================================================
// Accelerometer: hand moving -> the same beat blanking as the light-based check
// ===========================================================================
static bool imuMovingNow(unsigned long now) {
#if IMU_ENABLED
  return imu.ok() && imuMotion.moving(now, IMU_HOLD_MS);
#else
  (void)now; return false;
#endif
}

static int movNowMg() {
#if IMU_ENABLED
  return imu.ok() ? (int)(imuMotion.levelMg() + 0.5f) : -1;   // -1 = no accelerometer
#else
  return -1;
#endif
}

static void imuStart(bool first) {
#if IMU_ENABLED
  bool found = imu.begin(IMU_ADDR, first);
  if (!found && !imu.wrongChip()) found = imu.begin(IMU_ADDR ^ 1, first);   // SAO high: 0x69
  if (found) {
    imuMotion.reset(); imuFails = 0;
    Serial.print(F(">>> BMI160 found at 0x")); Serial.print(imu.addr(), HEX);
    Serial.println(F(" -- accelerometer motion blanking active."));
  } else if (imu.wrongChip()) {
    imuGaveUp = true;
    Serial.print(F(">>> Chip at the IMU address is not a BMI160 (ID 0x")); Serial.print(imu.chipId(), HEX);
    Serial.println(F(") -- running without the accelerometer."));
  } else if (first) {
    Serial.println(F(">>> No BMI160 -- light-based motion check only. Retrying every 10 s."));
  }
#else
  (void)first;
#endif
}

// every loop pass, BEFORE finger.update(), so this pass's samples see the movement
static void imuService(unsigned long now) {
#if IMU_ENABLED
  finger.setImuActive(!imuGaveUp && imu.ok());   // working accelerometer decides what is rough movement
  if (imuGaveUp) return;
  if (!imu.ok()) {
    if (now - lastImuRetryMs >= IMU_RETRY_MS) { lastImuRetryMs = now; imuStart(false); }
    return;
  }
  if (now - lastImuReadMs < IMU_READ_MS) return;
  lastImuReadMs = now;
  float ax, ay, az;
  if (!imu.readAccel(ax, ay, az)) {
    if (++imuFails >= IMU_FAIL_LIMIT) {
      imu.markLost(); lastImuRetryMs = now;
      Serial.println(F(">>> BMI160 stopped responding -- light-based motion check only."));
    }
    return;
  }
  imuFails = 0;
  imuMotion.update(ax, ay, az, now, IMU_MOTION_MG, IMU_TAU_MS);
  if (imuMotion.levelMg() >= IMU_HEAVY_MG) { lastImuHeavyMs = now; imuHeavySeen = true; }
  if (imuHeavySeen && now - lastImuHeavyMs < IMU_HOLD_MS)
    finger.setExternalMotionUntil(lastImuHeavyMs + IMU_HOLD_MS);         // heavy (>= 300 mg): discard everything
  else if (imuMotion.moving(now, IMU_HOLD_MS))
    finger.setShapeCheckUntil(imuMotion.movingUntil(IMU_HOLD_MS));       // 98-300 mg: keep only pulses with r >= 0.86
#else
  (void)now;
#endif
}

// ===========================================================================
// Session
// ===========================================================================
static void saveSnapshot(unsigned long now);

static void startT0(unsigned long now, bool isAuto = false) {
  bool refix = stage == STAGE_2_MONITORING;
  stage = STAGE_2_MONITORING; stage2StartMs = now;
  autoT0 = isAuto; autoT0Ms = now; readySinceMs = nextRemindMs = 0;
  lowPerf.setRef(finger.validBeats() > 0 ? finger.currentPI() : 0.0f);
  if (refix) Serial.println(F(">>> T0 re-set at the real pump start (AUTO T0 corrected)."));
  if (isAuto) Serial.println(F(">>> AUTO T0: READY for 30 min without T0 -- Stage 2 started automatically."));
  t0Armed = false; pvi.l2On = false; pviForceDue = false; pulse.start(now);
  rbvEst.start(now); l3Gate.reset(); techGate.reset(); sigPoor.start(now); faultSinceMs = 0;
  Serial.print(F(">>> T0: Stage 2 MONITORING. L1 (baseline PI/SDNN) = "));
  Serial.println(finger.baselineHighRisk() ? "HIGH-RISK" : "ok");
  Serial.println(pvi.refSet ? F(">>> PVi reference already set; L2 is judged from T+60.")
                            : F(">>> PVi reference not set yet -- still collecting valid PVi values."));
  saveSnapshot(now);
}

static void lockBaseline(unsigned long now) {
  bool sdnnOk = finger.hrvValid() && hrvPviOk();
  finger.captureBaselineFlag(sdnnOk);
  baselineTimerRunning = false;
  stage = STAGE_WAIT_T0;
  lowPerf.setRef(finger.validBeats() > 0 ? finger.currentPI() : 0.0f);
  Serial.print(F(">>> Baseline locked. L1 = ")); Serial.print(finger.baselineHighRisk() ? "HIGH-RISK" : "ok");
  if (sdnnOk) { Serial.print(F(" (SDNN 5 min = ")); Serial.print(finger.hrvSDNN(), 1); Serial.println(F(" ms)")); }
  else Serial.println(F(" (SDNN not usable -- L1 from PI only)"));
  if (t0Armed) startT0(now);
  else {
    readySinceMs = now; nextRemindMs = now + cfgT0RemindMs();
    Serial.println(F(">>> READY FOR DIALYSIS: hold the button 1 s at pump start (or serial 'p')."));
    saveSnapshot(now);
  }
}

static void startNewSession() {
  stage = STAGE_1_BASELINE; stage2StartMs = 0;
  t0Armed = false; pvi.reset(); pviForceDue = false; pulse.reset(); pulse.sim = 1.0f;
  lastBaselineWarnMs = lastRbvWaitMs = 0;
  rbvEst.reset(); finger.resetHistory(); finger.clearBaseline();
  l3Gate.reset(); techGate.reset(); sigPoor.reset(); btnFsm.reset(); beeper.stop(); faultSinceMs = 0;
  sessionFingerSeen = finger.fingerPresent();
  readySinceMs = nextRemindMs = 0;
  autoT0 = false; irr.reset(); lowPerf.reset(); btnGate.reset();
  baselineTimerRunning = finger.fingerPresent(); baselineStartMs = millis();
  Serial.println(F(">>> New session -- Stage 1: BASELINE."));
  saveSnapshot(millis());
}

static void endSession(unsigned long now) {
  stage = STAGE_ENDED; stage2StartMs = 0;
  t0Armed = false; pvi.reset(); pviForceDue = false; pulse.reset(); pulse.sim = 1.0f;
  rbvEst.reset(); finger.clearBaseline();
  l3Gate.reset(); techGate.reset(); btnGate.reset(); sigPoor.reset(); beeper.stop(); faultSinceMs = 0;
  readySinceMs = nextRemindMs = 0; autoT0 = false; irr.reset(); lowPerf.reset();
  baselineTimerRunning = false;
  Serial.println(F(">>> SESSION ENDED -- alarms off. Hold 3 s, release, double-click for a new patient."));
  saveSnapshot(now);
}

// ===========================================================================
// Saved session (flash). Times are saved as ages, so they survive millis() restarting.
// ===========================================================================
static void saveSnapshot(unsigned long now) {
  memset(&snap, 0, sizeof snap);
  snap.magic = SNAP_MAGIC; snap.ver = SNAP_VER; snap.size = sizeof snap;
  snap.stage = stage; snap.t0Armed = t0Armed; snap.autoT0 = autoT0;
  snap.refSet = pvi.refSet; snap.l2On = pvi.l2On;
  snap.l1High = finger.baselineHighRisk(); snap.fingerSeen = sessionFingerSeen;
  snap.baselinePVi = pvi.ref; snap.lowPerfRef = lowPerf.ref;
  snap.pulseRefSet = pulse.refSet; snap.pulseRef = pulse.ref; snap.pulseOn = pulse.on;
  pulse.saveBins(now, snap.psX, snap.psN, snap.psCov);
  snap.ageT0 = stage == STAGE_2_MONITORING ? (uint32_t)(now - stage2StartMs) : 0;
  snap.ageReady = readySinceMs ? (uint32_t)(now - readySinceMs) : 0;
  snap.ageAutoT0 = autoT0 ? (uint32_t)(now - autoT0Ms) : 0;
  snap.l3SilentLeft = l3Gate.cooldownLeftMs(now); snap.techSilentLeft = techGate.cooldownLeftMs(now);
  rbvEst.save(snap.rbv, now);
  prefs.putBytes("sess", &snap, sizeof snap);
  lastSnapMs = now;
}

// true if a session was put back
static bool restoreSnapshot(unsigned long now) {
  if (prefs.getBytesLength("sess") != sizeof snap) return false;
  prefs.getBytes("sess", &snap, sizeof snap);
  if (snap.magic != SNAP_MAGIC || snap.ver != SNAP_VER || snap.size != sizeof snap) return false;
  Stage st = (Stage)snap.stage;
  if (st == STAGE_ENDED) { stage = STAGE_ENDED; return true; }
  if (st != STAGE_WAIT_T0 && st != STAGE_2_MONITORING) return false;   // Stage 1: start the baseline again
  stage = st; t0Armed = snap.t0Armed; autoT0 = snap.autoT0;
  sessionFingerSeen = snap.fingerSeen;
  finger.restoreBaseline(snap.l1High);
  pvi.restore(snap.refSet, snap.baselinePVi, snap.l2On);     // tracking restarts: L2 resumes after ~1 min of valid values
  lowPerf.setRef(snap.lowPerfRef);
  pulse.restore(snap.pulseRefSet, snap.pulseRef, snap.pulseOn, snap.psX, snap.psN, snap.psCov, now);
  baselineTimerRunning = false;
  if (st == STAGE_WAIT_T0) {
    readySinceMs = now - snap.ageReady; if (!readySinceMs) readySinceMs = 1;
    unsigned long p = cfgT0RemindMs();
    nextRemindMs = readySinceMs + (snap.ageReady / p + 1) * p;
  } else {
    stage2StartMs = now - snap.ageT0;
    autoT0Ms = now - snap.ageAutoT0;
    rbvEst.load(snap.rbv, now);
    sigPoor.start(now);
  }
  if (snap.l3SilentLeft) { l3Gate.silenced = true; l3Gate.silentUntilMs = now + snap.l3SilentLeft; }
  if (snap.techSilentLeft) { techGate.silenced = true; techGate.silentUntilMs = now + snap.techSilentLeft; }
  return true;
}

// ===========================================================================
// Faults (0 = none, 1 sensor lost, 2 pressing too hard, 3 finger off, 4 no pulse)
// ===========================================================================
static uint8_t faultCode() {
  if (!finger.sensorOk()) return 1;
  if (faultTooHard) return 2;
  if (!finger.fingerPresent()) return 3;
  return faultNoPulse ? 4 : 0;
}
static const char *faultText(unsigned long now) {
  static const UiStr txt[] = { S_SENSOR_ERR, S_PRESS_LIGHTER, S_FINGER_OFF, S_NO_PULSE };
  uint8_t f = faultCode();
  if (f) return uiText(txt[f - 1]);
  (void)now;
  return finger.motionBlanked() ? uiText(S_HAND_MOVING) : "";    // readings actually paused
}

// ===========================================================================
// Button
// ===========================================================================
static void showToast(UiStr s, unsigned long now) { toastText = s; toastUntilMs = now + BTN_TOAST_MS; }

// Shut down: screen and buzzer off, saved session erased, deep sleep. The button wakes it
// (a restart: it boots to a new Stage 1). Needs the button on GPIO2-5 (D0-D3).
static void doShutdown() {
  buzzSet(false);
  Serial.println(F(">>> SHUTTING DOWN. Press the button to start again."));
  Serial.flush();
  prefs.remove("sess");
  if (canvas) { tft.sendCommand(ST77XX_DISPOFF); delay(5); tft.sendCommand(ST77XX_SLPIN); }
  if (PIN_TFT_BLK >= 0) { pinMode(PIN_TFT_BLK, OUTPUT); digitalWrite(PIN_TFT_BLK, LOW); gpio_hold_en((gpio_num_t)PIN_TFT_BLK); }   // backlight off, held in sleep
  digitalWrite(PIN_BUZZER, LOW);
  gpio_hold_en((gpio_num_t)PIN_BUZZER);                      // keep the buzzer driver low through deep sleep (a floating base rings it)
  while (digitalRead(PIN_BUTTON) == LOW) { esp_task_wdt_reset(); delay(10); }   // wait for the release
  delay(300);
  esp_task_wdt_reset();
  esp_task_wdt_delete(NULL);
  pinMode(PIN_BUTTON, INPUT_PULLUP);                         // keep the pull-up held in deep sleep (an external 10 k to 3V3 is safer)
  gpio_pullup_en((gpio_num_t)PIN_BUTTON); gpio_pulldown_dis((gpio_num_t)PIN_BUTTON);
  gpio_hold_en((gpio_num_t)PIN_BUTTON); gpio_deep_sleep_hold_en();
  esp_deep_sleep_enable_gpio_wakeup(1ULL << PIN_BUTTON, ESP_GPIO_WAKEUP_GPIO_LOW);
  esp_deep_sleep_start();
}

static void handleAction(BtnAction a, unsigned long now) {
  switch (a) {
    case BA_ROTATE:
      g_rot = (g_rot + 1) & 3;
      prefs.putUChar("rot", g_rot);
      if (canvas) { tft.setRotation(g_rot); pushRow = -1; lastDrawMs = 0; }   // redraw the whole frame now
      showToast(S_ROTATED, now);
      Serial.print(F(">>> Screen rotation ")); Serial.print(g_rot * 90); Serial.println(F(" degrees."));
      break;
    case BA_ARM_T0: t0Armed = true; Serial.println(F(">>> T0 ARMED -- starts when the baseline locks.")); break;
    case BA_START_T0: startT0(now, false); break;
    case BA_DISMISS: {
      unsigned long cd = cfgAlarmCooldownMs();
      if (l3Gate.dismiss(now, cd)) { Serial.print(F(">>> L3 alarm dismissed -- silent for ")); Serial.print(cd / 1000UL); Serial.println(F(" s.")); }
      else if (techGate.dismiss(now, cd)) { Serial.print(F(">>> Technical alarm dismissed -- silent for ")); Serial.print(cd / 1000UL); Serial.println(F(" s.")); }
      else if (pwrGate.dismiss(now, cd)) { Serial.print(F(">>> Power alarm dismissed -- silent for ")); Serial.print(cd / 1000UL); Serial.println(F(" s.")); }
      saveSnapshot(now);
      break;
    }
    case BA_ASK_NEW_PATIENT:
      Serial.println(stage == STAGE_ENDED || deviceFault ? F(">>> NEW PATIENT? double-click within 5 s to confirm.")
                                                         : F(">>> END SESSION? double-click within 5 s to confirm."));
      break;
    case BA_DO_NEW_PATIENT:
      if (deviceFault) { rtcCrashes = 0; Serial.println(F(">>> Restarting after DEVICE FAULT.")); delay(100); ESP.restart(); }
      if (stage == STAGE_ENDED) { startNewSession(); showToast(S_NEW_DONE, now); }
      else { endSession(now); showToast(S_ENDED, now); }
      break;
    case BA_ASK_SHUTDOWN: Serial.println(F(">>> SHUT DOWN? hold 6 s again within 10 s to confirm.")); break;
    case BA_DO_SHUTDOWN: doShutdown(); break;
    case BA_CANCELLED: showToast(S_CANCELLED, now); Serial.println(F(">>> CANCELLED.")); break;
    case BA_TOGGLE_LANG:
      g_uiLang ^= 1;
      prefs.putUChar("lang", g_uiLang);
      showToast(S_LANG_NAME, now);
      Serial.println(g_uiLang ? F(">>> Language: Bahasa Indonesia.") : F(">>> Language: English."));
      break;
    default: break;
  }
}

static void buttonUpdate(unsigned long now) {
  bool raw = digitalRead(PIN_BUTTON) == LOW;
  if (raw != btnRawLast) { btnRawLast = raw; btnEdgeMs = now; }
  if (now - btnEdgeMs >= BTN_DEBOUNCE_MS && raw != btnStable) {
    btnStable = raw;
    if (raw) btnPressMs = btnEdgeMs;
    else if (btnEdgeMs - btnPressMs >= BTN_STUCK_MS) {          // was stuck: the release does nothing
      btnFsm.reset();
      Serial.println(F(">>> Button released after being held too long -- no action taken."));
    }
    else handleAction(btnFsm.onRelease(btnEdgeMs - btnPressMs, btnContext(), now), now);
  }
  BtnAction t = btnFsm.tick(now, btnContext());
  if (t != BA_NONE) handleAction(t, now);
}

// ===========================================================================
// Screen: 240 x 240, drawn into a RAM canvas, sent in 15-row strips
// ===========================================================================
#define C_BLACK  0x0000
#define C_WHITE  0xFFFF
#define C_GREY   0x8410
#define C_DKGREY 0x2104
#define C_RED    0xF800
#define C_BLUE   0x001F
#define C_YELLOW 0xFFE0
#define C_ORANGE 0xFD20
#define C_GREEN  0x07E0
#define C_CYAN   0x07FF
#define C_AMBER  0xFDA0
#define C_MAGENTA 0xF81F
#define BOTTOM_Y 214                      // bottom bar: 214-239

static uint8_t fitSize(const char *s, uint8_t maxSize, int16_t width = SCR_W) {   // 20 chars at size 2 = full width
  size_t n = strlen(s);
  for (uint8_t sz = maxSize; sz > 1; sz--) if ((int16_t)(n * 6 * sz) <= width) return sz;
  return 1;
}
// built-in 6x8 font, scaled; y = top of the text
static void textC(const char *s, int16_t y, uint8_t maxSize, uint16_t fg) {
  GFXcanvas16 &c = *canvas;
  uint8_t sz = fitSize(s, maxSize);
  c.setFont(); c.setTextSize(sz); c.setTextColor(fg);
  c.setCursor((SCR_W - (int16_t)strlen(s) * 6 * sz) / 2, y); c.print(s);
}
static void textAt(const char *s, int16_t x, int16_t y, uint8_t size, uint16_t fg) {
  GFXcanvas16 &c = *canvas;
  c.setFont(); c.setTextSize(size); c.setTextColor(fg); c.setCursor(x, y); c.print(s);
}
// FreeSans font centred on cx; y = baseline
static void bigC(const char *s, const GFXfont *f, int16_t cx, int16_t y, uint16_t fg) {
  GFXcanvas16 &c = *canvas;
  int16_t x1, y1; uint16_t w, h;
  c.setFont(f); c.setTextSize(1); c.getTextBounds(s, 0, y, &x1, &y1, &w, &h);
  c.setTextColor(fg); c.setCursor(cx - (int16_t)w / 2 - x1, y); c.print(s);
  c.setFont();
}

// bottom bar: the prompt, or while the button is held a progress bar + what release will do
static UiStr holdNewStr() { return (stage == STAGE_ENDED || deviceFault) ? S_HOLD_NEW : S_HOLD_END; }

static void drawBottom(unsigned long now, const char *prompt, uint16_t fg, uint16_t bg) {
  GFXcanvas16 &c = *canvas;
  c.fillRect(0, BOTTOM_Y, SCR_W, SCR_H - BOTTOM_Y, bg);
  BtnContext ctx = btnContext();
  unsigned long hold = btnStable ? now - btnPressMs : 0;
  if (btnStable && hold >= 250 && (!btnFsm.pending || btnFsm.shutPending) && !btnGate.ringing) {
    unsigned long full = BTN_SHUTDOWN_MS;               // the bar runs to the 6 s shut-down hold
    int16_t w = (int16_t)(SCR_W * (hold > full ? full : hold) / full);
    BtnPreview pv = ButtonFsm::preview(hold, ctx);
    c.fillRect(0, BOTTOM_Y, SCR_W, 5, C_DKGREY);
    c.fillRect(0, BOTTOM_Y, w, 5, pv == PV_NONE ? C_CYAN : (pv == PV_SHUT ? C_ORANGE : C_GREEN));
    if (!ctx.alarmRinging && (stage == STAGE_1_BASELINE || stage == STAGE_WAIT_T0 || ctx.t0Fix))   // 1 s mark: T0 action
      c.fillRect(SCR_W * BTN_ACTION_MS / full - 1, BOTTOM_Y, 2, 5, C_WHITE);
    c.fillRect(SCR_W * (ctx.alarmRinging ? BTN_DISMISS_MS : BTN_NEWPATIENT_MS) / full - 1, BOTTOM_Y, 2, 5, C_WHITE);   // 2 s dismiss / 3 s end session
    const char *t;
    switch (pv) {
      case PV_DISMISS: t = uiText(S_REL_DISMISS); break;
      case PV_NEW:     t = uiText(S_REL_NEW); break;
      case PV_SHUT:    t = uiText(S_REL_SHUT); break;
      case PV_ARM:     t = ((now / 1000UL) & 1) ? uiText(holdNewStr()) : uiText(S_REL_ARM); break;
      case PV_START:   t = ((now / 1000UL) & 1) ? uiText(holdNewStr()) : uiText(S_REL_START); break;
      default:         t = uiText(btnFsm.shutPending ? S_SHUT_AGAIN : (ctx.alarmRinging ? S_HOLD_DISMISS : holdNewStr())); break;
    }
    textC(t, BOTTOM_Y + 9, 2, fg);
    return;
  }
  if (prompt && *prompt) textC(prompt, BOTTOM_Y + 6, 2, fg);
  // 2-4 quick taps so far: dots toward the 5-tap language switch
  if (btnFsm.clicks >= 2 && !btnFsm.pending) {
    for (uint8_t i = 0; i < BTN_LANG_CLICKS; i++) {
      if (i < btnFsm.clicks) c.fillCircle(SCR_W - 52 + i * 10, BOTTOM_Y + 2, 3, C_WHITE);
      else c.drawCircle(SCR_W - 52 + i * 10, BOTTOM_Y + 2, 3, C_GREY);
    }
  }
}

static const char *amberText(unsigned long now) {
  bool lp = lowPerfShown(), ir = irr.on;
  if (!lp && !ir) return nullptr;
  uint8_t k = (uint8_t)((now / 2000UL) % ((lp ? 3 : 0) + (ir ? 1 : 0)));
  if (lp && k < 3) return uiText(k == 0 ? S_LOW_PERF : (k == 1 ? S_CHECK_PT : S_WARM_HAND));
  return uiText(S_IRREG);
}

static const char *promptText(unsigned long now, uint16_t &fg) {
  fg = C_WHITE;
  if ((long)(noticeUntilMs - now) > 0) { fg = C_YELLOW; return uiText(((now / 2000UL) & 1) ? noticeB : noticeA); }
  if (stage == STAGE_ENDED) return "";                      // session ended: no sensor messages
  if (l3Gate.active && l3Gate.coolingDown(now)) {
    static char b[24]; fg = C_RED;
    snprintf(b, sizeof b, uiText(S_L3_SILENT), (unsigned)((l3Gate.cooldownLeftMs(now) + 59999UL) / 60000UL));
    if ((now / 2000UL) & 1) return b;
  }
  const char *f = faultText(now);
  if (sigPoor.poor) { fg = C_YELLOW; return ((now / 2000UL) & 1) ? uiText(S_MON_PAUSED) : (*f ? f : uiText(S_SIGNAL_POOR)); }
  if (*f) { fg = C_YELLOW; return f; }
  if (techGate.active && techGate.coolingDown(now)) {
    static char b2[24]; fg = C_CYAN;
    snprintf(b2, sizeof b2, uiText(S_TECH_SILENT), (unsigned)((techGate.cooldownLeftMs(now) + 59999UL) / 60000UL));
    return b2;
  }
  const char *amb = amberText(now);
  if (stage == STAGE_1_BASELINE) {
    if (amb && ((now / 2000UL) & 1)) { fg = C_AMBER; return amb; }
    return (t0Armed && (now / 3000UL) & 1) ? uiText(S_T0_ARMED) : uiText(S_KEEP_STILL);
  }
  if (stage == STAGE_WAIT_T0) {
    if (readySinceMs && now - readySinceMs >= cfgT0RemindMs() && ((now / 700UL) & 1)) { fg = C_YELLOW; return uiText(S_PUMP_Q); }
    if (amb) { fg = C_AMBER; return amb; }
    return "";
  }
  if (l3Gate.active) { fg = C_RED; return uiText(S_L3_CHECK); }
  if (amb) { fg = C_AMBER; return amb; }
  if (t0FixOpen(now)) { fg = C_GREEN; return uiText(S_AUTO_FIX); }
  return "";
}

static void drawBadge(int16_t &x, const char *t, uint16_t bg, uint16_t fg) {
  GFXcanvas16 &c = *canvas;
  int16_t w = (int16_t)strlen(t) * 12 + 8;
  x -= w;
  c.fillRoundRect(x, 2, w, 20, 4, bg);
  textAt(t, x + 4, 5, 2, fg);
  x -= 4;
}

static void drawTopBar(unsigned long now, const char *left) {
  GFXcanvas16 &c = *canvas;
  c.fillRect(0, 0, SCR_W, 24, C_DKGREY);
  textAt(left, 4, 5, 2, C_WHITE);
  int16_t x = SCR_W - 2;
  if (techGate.active) drawBadge(x, "!", C_BLUE, C_WHITE);       // silenced technical alarm
  if (l3Gate.active) drawBadge(x, "L3", C_RED, C_WHITE);         // silenced L3
  if (l2Flag()) drawBadge(x, "L2", C_ORANGE, C_BLACK);
  if (l1Flag()) drawBadge(x, "L1", C_YELLOW, C_BLACK);
  (void)now;
}

static void stageLabel(char *b, size_t n, unsigned long now) {
  if (stage == STAGE_1_BASELINE) {
    unsigned long dur = cfgBaselineDurationMs() / 1000UL, el = baselineTimerRunning ? (now - baselineStartMs) / 1000UL : 0;
    snprintf(b, n, uiText(S_BASELINE_FMT), (unsigned)(el > dur ? dur : el), (unsigned)dur);
  } else if (stage == STAGE_WAIT_T0) snprintf(b, n, "%s", uiText(S_READY));
  else { unsigned long m = (now - stage2StartMs) / 60000UL; snprintf(b, n, "T+%02lu:%02lu", m / 60UL, m % 60UL); }
}

// amber warnings: 3 px border; demo mode: magenta DEMO tag under the top bar
static void drawOverlays() {
  GFXcanvas16 &c = *canvas;
  if (irr.on || lowPerfShown())
    for (uint8_t i = 0; i < 3; i++) c.drawRect(i, 24 + i, SCR_W - 2 * i, BOTTOM_Y - 24 - 2 * i, C_AMBER);
  if (g_demoMode) { c.fillRect(SCR_W - 30, 26, 28, 11, C_MAGENTA); textAt("DEMO", SCR_W - 28, 28, 1, C_WHITE); }
}

// small strip under PI / RBV: two label + value pairs that change by stage
static void stripPair(int16_t x, const char *label, const char *value) {
  textAt(label, x, 180, 1, C_GREY);
  textAt(value, x, 192, 2, C_WHITE);
}

static void drawMain(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  char b[28], v[12], w[12];
  c.fillScreen(C_BLACK);
  stageLabel(b, sizeof b, now);
  drawTopBar(now, b);
  // heart rate, large
  textAt(uiText(S_HR), 6, 30, 2, C_GREY);
  if (finger.bpm() >= 1.0f && finger.fingerPresent()) snprintf(v, sizeof v, "%d", (int)(finger.bpm() + 0.5f)); else strcpy(v, "--");
  bigC(v, &FreeSansBold24pt7b, 100, 82, C_WHITE);
  textAt("bpm", 176, 66, 2, C_GREY);
  c.drawFastHLine(0, 94, SCR_W, C_DKGREY);
  // PI (left) and RBV (right)
  c.drawFastVLine(120, 98, 74, C_DKGREY);
  textAt("PI", 6, 100, 2, C_GREY);
  if (finger.validBeats() > 0 && finger.fingerPresent()) snprintf(v, sizeof v, "%.2f", finger.currentPI()); else strcpy(v, "--");
  bigC(v, &FreeSansBold18pt7b, 60, 160, C_WHITE);
  textAt("RBV %", 126, 100, 2, C_GREY);
  if (rbvEst.rbvReady()) snprintf(v, sizeof v, "%.1f", rbvEst.rbv()); else strcpy(v, "--");
  bigC(v, &FreeSansBold18pt7b, 180, 160, l3Gate.active ? C_RED : C_WHITE);
  c.drawFastHLine(0, 174, SCR_W, C_DKGREY);
  // strip: baseline SDNN + clean beats (L1) | ready SDNN + PVi | monitoring pulse size m + dPVi (L3, L2)
  if (stage == STAGE_2_MONITORING) {
    if (pulse.mOk) snprintf(v, sizeof v, "%.2f", pulse.m); else strcpy(v, "--");
    if (pviShown()) snprintf(w, sizeof w, "%+d%%", (int)lroundf(pvi.dPct())); else strcpy(w, "--");
    stripPair(6, uiText(S_PULSE_SIZE), v);
    stripPair(126, "dPVi", w);
  } else {
    if (sdnnShown()) snprintf(v, sizeof v, "%dms", (int)(finger.hrvSDNN() + 0.5f)); else strcpy(v, "--");
    stripPair(6, "SDNN 5m", v);
    if (stage == STAGE_1_BASELINE) {
      snprintf(w, sizeof w, "%u/%u", (unsigned)finger.validBeats(), (unsigned)cfgBaselineMinBeats());
      stripPair(126, uiText(S_BEATS), w);
    } else {
      if (pvi.trackOk && hrvPviOk() && finger.fingerPresent()) snprintf(w, sizeof w, "%d%%", (int)(pvi.track + 0.5f)); else strcpy(w, "--");
      stripPair(126, "PVi", w);
    }
  }
  drawOverlays();
  uint16_t fg; const char *p = promptText(now, fg);
  drawBottom(now, p, fg, C_DKGREY);
}

// READY: slow green pulse, READY FOR DIALYSIS, small vitals; no sound (flashing prompt from 5 min)
static void drawReady(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  char b[28], v[12], w[12];
  unsigned long ph = now % READY_PULSE_MS;
  float tri = ph < READY_PULSE_MS / 2 ? (float)ph / (READY_PULSE_MS / 2) : (float)(READY_PULSE_MS - ph) / (READY_PULSE_MS / 2);
  uint16_t g = (uint16_t)(6 + tri * 30.0f);                 // green channel 6..36 of 63
  c.fillScreen((uint16_t)(g << 5));
  drawTopBar(now, uiText(S_READY));
  textC(uiText(S_READY_DIAL), 56, 3, C_WHITE);
  textC(uiText(S_PRESS_START), 96, 2, C_WHITE);
  if (finger.bpm() >= 1.0f && finger.fingerPresent()) snprintf(v, sizeof v, "%d", (int)(finger.bpm() + 0.5f)); else strcpy(v, "--");
  if (finger.validBeats() > 0 && finger.fingerPresent()) snprintf(w, sizeof w, "%.2f", finger.currentPI()); else strcpy(w, "--");
  snprintf(b, sizeof b, "HR %s  PI %s", v, w);
  textC(b, 146, 2, C_WHITE);
  if (sdnnShown()) snprintf(v, sizeof v, "%dms", (int)(finger.hrvSDNN() + 0.5f)); else strcpy(v, "--");
  snprintf(b, sizeof b, "SDNN 5m %s", v);
  textC(b, 172, 2, C_WHITE);
  drawOverlays();
  uint16_t fg; const char *p = promptText(now, fg);
  drawBottom(now, p, fg, C_DKGREY);
}

// SESSION ENDED: alarms off, waiting for the nurse to start a new patient
static void drawEnded(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  c.fillScreen(C_BLACK);
  drawTopBar(now, "");
  textC(uiText(S_ENDED), 64, 3, C_WHITE);
  textC(uiText(S_HOLD_NEW), 120, 2, C_GREY);
  textC(uiText(S_REL_NEW), 146, 2, C_GREY);
  drawOverlays();
  uint16_t fg; const char *p = promptText(now, fg);
  drawBottom(now, p, fg, C_DKGREY);
}

// DEVICE FAULT: restarted too often; monitoring off until the nurse restarts it
static void drawFault(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  uint16_t bg = ((now / 1000UL) & 1) ? C_BLUE : C_BLACK;
  c.fillScreen(bg);
  textC(uiText(S_DEV_FAULT), 30, 3, C_WHITE);
  textC(uiText(S_RESTART_LOOP), 80, 2, C_WHITE);
  textC(uiText(S_MON_PAUSED), 110, 2, C_WHITE);
  textC(uiText(S_HOLD_NEW), 160, 2, C_WHITE);
  textC(uiText(S_REL_NEW), 186, 2, C_WHITE);
  drawBottom(now, "", C_WHITE, C_DKGREY);
}

static void drawL3(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  char b[28], x1[12], x2[12];
  uint16_t bg = l3Gate.phaseOn(now, BEEP_L3_ON_MS, BEEP_L3_OFF_MS) ? C_RED : C_BLACK;
  c.fillScreen(bg);
  textC(uiText(S_L3_TITLE), 24, 4, C_WHITE);
  textC(uiText(S_L3_CHECK), 88, 3, bg == C_RED ? C_WHITE : C_RED);
  if (rbvEst.rbvReady()) snprintf(x1, sizeof x1, "%.1f%%", rbvEst.rbv()); else strcpy(x1, "--");
  if (rbvEst.rateReady()) snprintf(x2, sizeof x2, "%.1f%%/h", rbvEst.rate()); else strcpy(x2, "--");
  snprintf(b, sizeof b, "RBV %s %s", x1, x2);
  textC(b, 150, 2, C_WHITE);
  if (pulse.mOk) { snprintf(b, sizeof b, "%s %.2f", uiText(S_PULSE_SIZE), pulse.m); textC(b, 120, 2, C_WHITE); }
  drawBottom(now, uiText(S_HOLD_DISMISS), C_WHITE, bg == C_RED ? 0x9000 : C_DKGREY);
}

static void drawTech(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  const AlarmGate &g = btnGate.ringing ? btnGate : techGate;
  uint16_t bg = g.phaseOn(now, BEEP_TECH_ON_MS, BEEP_TECH_OFF_MS) ? C_BLUE : C_BLACK;
  c.fillScreen(bg);
  if (btnGate.ringing) {                                        // button held too long
    textC(uiText(S_TECH_BTN), 24, 4, C_WHITE);
    textC(uiText(S_BTN_STUCK), 88, 3, bg == C_BLUE ? C_WHITE : C_CYAN);
    textC(uiText(S_BTN_RELEASE), 150, 2, C_WHITE);
    drawBottom(now, uiText(S_BTN_RELEASE), C_WHITE, bg == C_BLUE ? 0x0010 : C_DKGREY);
    return;
  }
  textC(uiText(S_TECH_TITLE), 24, 4, C_WHITE);
  const char *f = faultText(now);
  textC(*f ? f : uiText(S_SIGNAL_POOR), 88, 3, bg == C_BLUE ? C_WHITE : C_CYAN);
  textC(uiText(S_MON_PAUSED), 150, 2, C_WHITE);
  drawBottom(now, uiText(S_HOLD_DISMISS), C_WHITE, bg == C_BLUE ? 0x0010 : C_DKGREY);
}

static void drawPower(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  uint16_t bg = pwrGate.phaseOn(now, BEEP_PWR_ON_MS, BEEP_PWR_OFF_MS) ? C_BLUE : C_BLACK;
  c.fillScreen(bg);
  textC(uiText(S_PWR_ALARM), 24, 3, C_WHITE);
  textC(uiText(S_ON_BATT), 88, 3, bg == C_BLUE ? C_WHITE : C_CYAN);
  textC(uiText(S_PLUG_IN), 150, 2, C_WHITE);
  drawBottom(now, uiText(S_HOLD_DISMISS), C_WHITE, bg == C_BLUE ? 0x0010 : C_DKGREY);
}

// SHUT DOWN? -- hold 6 s again before the time bar runs out
static void drawShutConfirm(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  c.fillScreen(C_BLACK);
  c.drawRect(0, 0, SCR_W, SCR_H, C_RED);
  textC(uiText(S_Q_SHUT), 24, 4, C_YELLOW);
  textC(uiText(S_SHUT_AGAIN), 96, 3, C_WHITE);
  unsigned long left = (long)(btnFsm.shutDeadlineMs - now) > 0 ? btnFsm.shutDeadlineMs - now : 0;
  c.fillRect(0, 172, SCR_W, 6, C_DKGREY);
  c.fillRect(0, 172, (int16_t)(SCR_W * left / BTN_SHUTDOWN_WINDOW_MS), 6, C_RED);
  textC(uiText(S_SHUT_NO), 196, 2, C_GREY);
  drawBottom(now, "", C_WHITE, C_BLACK);
}

// NEW PATIENT? -- two circles fill as the nurse double-clicks; the next one blinks
static void drawConfirm(unsigned long now) {
  GFXcanvas16 &c = *canvas;
  c.fillScreen(C_BLACK);
  c.drawRect(0, 0, SCR_W, SCR_H, C_ORANGE);
  textC(uiText(stage == STAGE_ENDED || deviceFault ? S_Q_NEW : S_Q_END), 24, 3, C_YELLOW);
  for (uint8_t i = 0; i < 2; i++) {
    int16_t cx = 90 + i * 60, cy = 92;
    if (i < btnFsm.confirmClicks) c.fillCircle(cx, cy, 18, C_GREEN);
    else if (i == btnFsm.confirmClicks && ((now / 250UL) & 1)) c.fillCircle(cx, cy, 18, C_WHITE);
    else c.drawCircle(cx, cy, 18, C_WHITE);
  }
  textC(uiText(S_DBL_YES), 136, 2, C_WHITE);
  unsigned long left = (long)(btnFsm.deadlineMs - now) > 0 ? btnFsm.deadlineMs - now : 0;
  c.fillRect(0, 172, SCR_W, 6, C_DKGREY);
  c.fillRect(0, 172, (int16_t)(SCR_W * left / BTN_CONFIRM_WINDOW_MS), 6, C_ORANGE);
  textC(uiText(S_WAIT_NO), 196, 2, C_GREY);
}

static void drawToast() {
  GFXcanvas16 &c = *canvas;
  if (toastText == S_ROTATED) {                                 // arrow to the new top of the screen
    c.fillTriangle(120, 30, 96, 62, 144, 62, C_WHITE);
    c.fillRect(112, 62, 16, 20, C_WHITE);
  }
  c.fillRoundRect(10, 88, SCR_W - 20, 64, 8, C_DKGREY);
  c.drawRoundRect(10, 88, SCR_W - 20, 64, 8, C_WHITE);
  const char *t = uiText(toastText);
  uint8_t sz = fitSize(t, 3, SCR_W - 30);
  c.setFont(); c.setTextSize(sz); c.setTextColor(C_WHITE);
  c.setCursor((SCR_W - (int16_t)strlen(t) * 6 * sz) / 2, 120 - 4 * sz); c.print(t);
}

static void drawFrame(unsigned long now) {
  canvas->setTextWrap(false);
  if (btnFsm.shutPending) drawShutConfirm(now);
  else if (btnFsm.pending) drawConfirm(now);
  else if (deviceFault) drawFault(now);
  else if (l3Gate.ringing) drawL3(now);
  else if (techGate.ringing || btnGate.ringing) drawTech(now);
  else if (pwrGate.ringing) drawPower(now);
  else if (stage == STAGE_ENDED) drawEnded(now);
  else if (stage == STAGE_WAIT_T0) drawReady(now);
  else drawMain(now);
  if ((long)(toastUntilMs - now) > 0 && !btnFsm.pending && !btnFsm.shutPending) drawToast();
}

static void pushStrip() {
  if (pushRow < 0 || !canvas) return;
  int16_t h = SCR_H - pushRow; if (h > TFT_CHUNK_ROWS) h = TFT_CHUNK_ROWS;
  tft.startWrite();
  tft.setAddrWindow(0, pushRow, SCR_W, h);
  tft.writePixels(canvas->getBuffer() + (uint32_t)pushRow * SCR_W, (uint32_t)SCR_W * h);
  tft.endWrite();
  pushRow += h;
  if (pushRow >= SCR_H) pushRow = -1;
}

static void screenBegin() {
  SPI.begin(PIN_TFT_SCK, -1, PIN_TFT_MOSI, -1);
  tft.init(TFT_NATIVE_W, TFT_NATIVE_H, TFT_SPI_MODE_NUM == 3 ? SPI_MODE3 : SPI_MODE0);
  tft.setSPISpeed(TFT_SPI_HZ);
  tft.setRotation(g_rot);
  tft.fillScreen(C_BLACK);
  if (PIN_TFT_BLK >= 0) { gpio_hold_dis((gpio_num_t)PIN_TFT_BLK); pinMode(PIN_TFT_BLK, OUTPUT); digitalWrite(PIN_TFT_BLK, HIGH); }   // backlight on
  canvas = new GFXcanvas16(SCR_W, SCR_H);
  if (!canvas || !canvas->getBuffer()) {
    Serial.println(F("WARNING: no memory for the screen buffer -- screen off."));
    delete canvas; canvas = nullptr;
  }
}

// ===========================================================================
// Serial output
// ===========================================================================
static void printTelemetry(unsigned long now) {
  if (rawStream) Serial.print(F("# "));
  Serial.print(F("t="));      Serial.print(now / 1000); Serial.print('s');
  Serial.print(F(" beats=")); Serial.print(finger.beatCount());
  // alarm inputs
  Serial.print(F(" | BPM="));  Serial.print(finger.bpm(), 0);
  Serial.print(F(" PI="));     Serial.print(finger.currentPI(), 2);
  Serial.print(F(" SDNN5m=")); if (sdnnShown()) Serial.print(finger.hrvSDNN(), 1); else Serial.print(F("--"));
  Serial.print(F("(cov "));   Serial.print((int)(finger.hrvCover() * 100.0f + 0.5f)); Serial.print(F("%)"));
  Serial.print(F(" PVi="));    Serial.print(finger.currentPVi(), 1);
  Serial.print(F(" ref="));    if (pvi.refSet) Serial.print(pvi.ref, 1); else { Serial.print(pvi.refN); Serial.print('/'); Serial.print(cfgPviRefSamples()); }
  Serial.print(F(" dPVi%="));  if (pviShown()) Serial.print(pvi.dPct(), 1); else Serial.print(F("--"));
  Serial.print(F(" gate="));   Serial.print(hrvPviOk() ? F("on") : F("OFF"));
  Serial.print(F(" PS="));     if (pulse.mOk) Serial.print(pulse.m, 2); else Serial.print(F("--"));
  if (pulse.refSet) { Serial.print(F("(ref ")); Serial.print(pulse.ref, 0); Serial.print(')'); }
  if (pulse.sim < 1.0f) Serial.print(F(" PSSIM"));
  Serial.print(F(" T="));      Serial.print(finger.dieTempC(), 1);
  Serial.print(F(" RBV="));
  if (rbvEst.rbvReady()) { Serial.print(rbvEst.rbv(), 1); Serial.print('%'); } else Serial.print(F("--"));
  Serial.print(F(" rate="));
  if (rbvEst.rateReady()) { Serial.print(rbvEst.rate(), 1); Serial.print(F("%/h")); } else Serial.print(F("--"));
  // alarms: 0 off, 1 ringing, 2 dismissed (cooldown)
  Serial.print(F(" | L1="));   Serial.print(l1Flag() ? 1 : 0);
  Serial.print(F(" L2="));     Serial.print(l2Flag() ? 1 : 0);
  Serial.print(F(" L3="));     Serial.print(l3Gate.ringing ? 1 : (l3Gate.active ? 2 : 0));
  Serial.print(F(" TECH="));   Serial.print(techGate.ringing ? 1 : (techGate.active ? 2 : 0));
  Serial.print(F(" BTN="));    Serial.print(btnGate.ringing ? 1 : 0);
  Serial.print(F(" PWR="));    Serial.print(pwrGate.ringing ? 1 : (usb.lost() ? 2 : 0));   // 0 USB ok, 1 ringing, 2 on battery (dismissed)
#if IMU_ENABLED
  if (imu.ok()) { Serial.print(F(" mov=")); Serial.print(imuMotion.levelMg(), 0); Serial.print(F("mg")); }
#endif
  // raw values
  Serial.print(F(" | ir="));   Serial.print(finger.rawIR());
  Serial.print(F(" red="));    Serial.print(finger.rawRed());
  // status
  Serial.print(F(" IRR="));    Serial.print(irr.on ? 1 : 0); Serial.print('('); Serial.print(irr.nrmssd, 2); Serial.print(')');
  Serial.print(F(" LP="));     Serial.print(lowPerfShown() ? 1 : 0);
  Serial.print(F(" r="));      Serial.print(finger.lastShapeCorr(), 2);
  Serial.print(F(" odd="));    Serial.print(finger.oddPulses());
  Serial.print(F(" disc="));   Serial.print(finger.shapeRejects());
  Serial.print(F(" win="));    Serial.print(sqiWin.usable ? 1 : 0);
  Serial.print(F(" | "));      Serial.print(stage == STAGE_1_BASELINE ? "STAGE1" : (stage == STAGE_WAIT_T0 ? "READY" : (stage == STAGE_2_MONITORING ? "STAGE2" : "ENDED")));
  if (autoT0) Serial.print(F(" AUTO-T0"));
  if (!finger.sensorOk()) Serial.print(F(" SENSOR-LOST"));
  else if (!finger.fingerPresent()) Serial.print(F(" FINGER-OFF"));
  if (rbvEst.simActive()) Serial.print(F(" SIM"));
  if (g_demoMode) Serial.print(F(" DEMO"));
  Serial.println();
}

static void printRbvStatus() {
  Serial.println(F("--- RBV status ---"));
  Serial.print(F("model ")); Serial.print(HB_MODEL_NAME);
  Serial.print(F(": CV MAE ")); Serial.print(HB_MODEL_CV_MAE, 2);
  Serial.print(F(" g/dL vs constant ")); Serial.print(HB_MODEL_BASELINE_MAE, 2); Serial.println(F(" g/dL"));
  Serial.print(F("Hb0: "));
  if (rbvEst.hb0Locked()) { Serial.print(rbvEst.hb0(), 2); Serial.println(F(" g/dL")); }
  else { Serial.print(F("not locked, windows ")); Serial.print(rbvEst.baseCount()); Serial.print('/'); Serial.println(cfgRbvBaselineMinWin()); }
  Serial.print(F("windows valid ")); Serial.print(rbvEst.validWindows());
  Serial.print(F(", discarded ")); Serial.println(rbvEst.discardedWindows());
  Serial.print(F("last window Hb (newest first):"));
  for (uint8_t i = 0; i < 5; i++) { float v; if (!rbvEst.recentHb(i, v)) break; Serial.print(' '); Serial.print(v, 2); }
  Serial.println();
  if (rbvEst.simActive()) { Serial.print(F("SIM: RBV lowered by ")); Serial.print(rbvEst.simSteps()); Serial.println(F(" point(s)")); }
}

static void handleSerial(unsigned long now) {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'q' || c == 'Q') {               // case matters: q = halve the pulse size of new beats, Q = clear
    if (c == 'Q') { pulse.sim = 1.0f; Serial.println(F(">>> Pulse size SIM cleared.")); }
    else if (stage != STAGE_2_MONITORING) Serial.println(F(">>> q needs Stage 2."));
    else { pulse.sim *= 0.5f; if (pulse.sim < 0.05f) pulse.sim = 0.05f; Serial.print(F(">>> Pulse size SIM: new beats x ")); Serial.print(pulse.sim, 2); Serial.println(F(". Q clears.")); }
    return;
  }
  if (c == 'v' || c == 'V') {               // case matters: v = one step, V = clear
    if (c == 'V') { rbvEst.simClear(); Serial.println(F(">>> RBV SIM cleared.")); }
    else if (stage != STAGE_2_MONITORING || !rbvEst.hb0Locked()) Serial.println(F(">>> v needs Stage 2 with Hb0 locked (type h)."));
    else { rbvEst.simStep(); Serial.print(F(">>> RBV SIM: -")); Serial.print(rbvEst.simSteps()); Serial.println(F(" point(s). V clears.")); }
    return;
  }
  switch (c | 0x20) {                       // lower case
    case 's':
      if (stage != STAGE_1_BASELINE) break;
      if (finger.readyForBaseline()) lockBaseline(now);      // SDNN needs the full 5 min: L1 then rests on PI
      else { Serial.print(F("Not enough clean beats yet (")); Serial.print(finger.validBeats()); Serial.print('/');
             Serial.print(cfgBaselineMinBeats()); Serial.println(F(") -- keep the finger still.")); }
      break;
    case 'c':
      if (stage == STAGE_2_MONITORING) { pviForceDue = true; Serial.println(F(">>> L2 judged now (as if T+60).")); }
      break;
    case 'p': handleAction(btnFsm.onRelease(BTN_ACTION_MS, btnContext(), now), now); break;
    case 'x': handleAction(btnFsm.onRelease(BTN_DISMISS_MS, btnContext(), now), now); break;
    case 'l': handleAction(BA_TOGGLE_LANG, now); break;
    case 'u': simUsbLost = !simUsbLost; Serial.println(simUsbLost ? F(">>> USB SIM: cable 'removed'. u restores.") : F(">>> USB SIM cleared.")); break;
    case 'n': startNewSession(); break;
    case 'd':
      g_demoMode = !g_demoMode;
      Serial.println(g_demoMode ? F(">>> DEMO MODE ON: short timings, not for real monitoring.") : F(">>> Demo mode OFF."));
      startNewSession();
      break;
    case 'r':
      rawStream = !rawStream;
      Serial.println(rawStream ? F("# RAW CAPTURE ON: ms,red,ir,mov at 100 lines/s (mov = movement mg, -1 = no BMI160). Summary lines start with #. Type r to stop.")
                               : F("# RAW CAPTURE OFF."));
      break;
    case 'h': printRbvStatus(); break;
    case 'o': handleAction(BA_ROTATE, now); break;
    case 'e': if (stage != STAGE_ENDED) endSession(now); break;
  }
}

// ===========================================================================
// setup / loop
// ===========================================================================
static const __FlashStringHelper *resetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return F("power on");
    case ESP_RST_BROWNOUT: return F("brownout (power dipped)");
    case ESP_RST_SW: return F("software restart");
    case ESP_RST_PANIC: return F("crash");
    case ESP_RST_TASK_WDT: case ESP_RST_INT_WDT: case ESP_RST_WDT: return F("watchdog");
    case ESP_RST_EXT: return F("reset button");
    default: return F("other");
  }
}

void setup() {
  Serial.begin(115200);
  // ---- watchdog + crash counter (RTC memory survives a restart, not a power cut) ----
  esp_reset_reason_t rr = esp_reset_reason();
  bool crash = rr == ESP_RST_PANIC || rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT;
  if (rtcMagic != RTC_MAGIC) { rtcMagic = RTC_MAGIC; rtcCrashes = 0; }
  rtcCrashes = crash ? rtcCrashes + 1 : 0;
  deviceFault = rtcCrashes >= CRASH_LIMIT;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  {                                         // core 3.x (ESP-IDF 5): settings struct; the core has usually started it
    esp_task_wdt_config_t wcfg;
    wcfg.timeout_ms = WDT_TIMEOUT_S * 1000UL;
    wcfg.idle_core_mask = 0;                // watch only this loop, not the idle task
    wcfg.trigger_panic = true;              // timeout -> restart
    if (esp_task_wdt_reconfigure(&wcfg) != ESP_OK) esp_task_wdt_init(&wcfg);
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);   // core 2.x: also re-configures it if the core already started it
#endif
  esp_task_wdt_add(NULL);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);                 // never block when nothing has the port open
#endif
  gpio_deep_sleep_hold_dis();                // woke from shutdown: release the pins held during sleep
  gpio_hold_dis((gpio_num_t)PIN_BUZZER); gpio_hold_dis((gpio_num_t)PIN_BUTTON);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  btnStable = btnRawLast = digitalRead(PIN_BUTTON) == LOW;
  buzzInit();
#if PWR_SENSE_ENABLED
  pinMode(PIN_VBUS_SENSE, INPUT);
#endif
  usb.reset(true, millis());
  prefs.begin("idh", false);
  g_uiLang = prefs.getUChar("lang", UI_LANG_ID) ? 1 : 0;
  g_rot = prefs.getUChar("rot", TFT_ROTATION) & 3;
  screenBegin();
  delay(200);
  Serial.println(F("=== IDH bracelet ==="));
  Serial.print(F("Reset reason: ")); Serial.println(resetName(rr));
  if (deviceFault) {
    Serial.print(F("*** DEVICE FAULT: ")); Serial.print(rtcCrashes);
    Serial.println(F(" crash restarts in a row. Monitoring off. Hold 3 s, release, double-click to restart. ***"));
    return;
  }
  Serial.println(g_uiLang ? F("Language: Bahasa Indonesia (5 quick taps or 'l' to switch).")
                          : F("Language: English (5 quick taps or 'l' to switch)."));
  if (g_demoMode) Serial.println(F("*** DEMO MODE: short timings ('d' switches it off) ***"));
  if (!finger.begin()) Serial.println(F("WARNING: MAX30102 not responding (SDA D4, SCL D5). Retrying every 3 s."));
  imuStart(true);
#if IMU_ENABLED
  lastImuRetryMs = millis();
#endif
  rbvEst.reset();
  beeper.start(PAT_STARTUP, millis());
  if (restoreSnapshot(millis())) {
    bool power = !(crash || rr == ESP_RST_SW);
    if (stage != STAGE_ENDED) {
      noticeA = power ? S_PWR_LOST : S_RESTARTED; noticeB = power ? S_TIMING_OFF : S_RESTARTED;
      noticeUntilMs = millis() + NOTICE_MS;
      Serial.println(power ? F(">>> Saved session resumed after a POWER LOSS -- time off is unknown, timing may be off.")
                           : F(">>> Saved session resumed after a restart."));
    } else Serial.println(F(">>> Last session was ENDED. Hold 3 s, release, double-click for a new patient."));
  }
  Serial.println(F("Stage 1: BASELINE. Finger in the clip, hand still."));
  Serial.println(F("Commands: s c p x l n d r h v V (see the top of idh_bracelet.ino)."));
}

void loop() {
  esp_task_wdt_reset();                       // watchdog: still running
  if (rtcCrashes && millis() > CRASH_STABLE_MS) rtcCrashes = 0;
  if (deviceFault) {                          // no sensors; fault screen + long beeps until restarted
    unsigned long now = millis();
    buttonUpdate(now);
    buzzSet(((now / 1000UL) & 1) && !btnFsm.pending);
    if (canvas) {
      if (pushRow < 0 && now - lastDrawMs >= DISPLAY_FAST_MS) { lastDrawMs = now; drawFrame(now); pushRow = 0; }
      pushStrip();
    }
    return;
  }
  // ---- sensor lost: retry every 3 s (begin() also frees a stuck I2C bus) ----
  {
    static unsigned long lastRetryMs = 0;
    static bool wasOk = false;
    if (wasOk && !finger.sensorOk()) Serial.println(F(">>> MAX30102 stopped responding -- reconnecting..."));
    wasOk = finger.sensorOk();
    if (!wasOk && millis() - lastRetryMs >= 3000UL) {
      lastRetryMs = millis();
      if (finger.begin()) { Serial.println(F(">>> MAX30102 found.")); wasOk = true; }
    }
  }
  imuService(millis());
  finger.update();
  unsigned long now = millis();

  // ---- every (red, IR) sample: RBV estimator + raw capture ----
  PPGFinger::RbvPair p;
  while (finger.takeRBVSample(p)) {
    bool ok = p.ok && !faultTooHard && !faultNoPulse && p.red < SATURATION_IR_THRESHOLD && p.ir < SATURATION_IR_THRESHOLD;
    rbvEst.pushSample((float)p.red, (float)p.ir, ok, p.beats, p.t);
    if (rawStream) { Serial.print(p.t); Serial.print(','); Serial.print(p.red); Serial.print(','); Serial.print(p.ir);
                     Serial.print(','); Serial.println(movNowMg()); }
  }

  // ---- finger on/off: (re)starts the Stage 1 baseline window ----
  bool fp = finger.fingerPresent();
  if (fp && !wasFingerPresent && stage == STAGE_1_BASELINE) {
    finger.resetHistory(); pvi.reset(); baselineStartMs = now; baselineTimerRunning = true;
    Serial.print(F(">>> Finger detected -- baseline started (")); Serial.print(cfgBaselineDurationMs() / 1000UL); Serial.println(F(" s)."));
  } else if (!fp && wasFingerPresent && stage == STAGE_1_BASELINE) {
    baselineTimerRunning = false;
    Serial.println(F(">>> Finger removed -- baseline restarts when it is back."));
  }
  wasFingerPresent = fp;
  if (fp && stage != STAGE_ENDED) sessionFingerSeen = true;

  // ---- 10 s window check on kept beats ----
  if (finger.beatCount() != lastSqiBeats) { lastSqiBeats = finger.beatCount(); sqiWin.onBeat(finger.lastBeatTimeMs()); }
  sqiWin.tick(now);

  // ---- amber warnings: irregular rhythm (any stage), low perfusion (Stage 2) ----
  { float ibi; while (finger.takeRawIbi(ibi)) if (stage != STAGE_ENDED) irr.push(ibi); }
  { bool was = irr.on; irr.update(now);
    if (irr.on != was) Serial.println(irr.on ? F(">>> AMBER: IRREGULAR RHYTHM (beat intervals irregular for 30 s).") : F(">>> Irregular rhythm warning cleared.")); }
  { bool was = lowPerf.on;
    lowPerf.update(stage == STAGE_2_MONITORING, fp && finger.cleanNow() && !faultNoPulse, finger.currentPI(), now, cfgLowPerfHoldMs());
    if (lowPerf.on != was) Serial.println(lowPerf.on ? F(">>> AMBER: LOW PERFUSION (PI under half its T0 value) -- check patient, warm hand?") : F(">>> Low perfusion warning cleared.")); }

  // ---- kept beats -> L3 pulse size (Stage 2 only) ----
  { unsigned long bt; float ba;
    while (finger.takeBeatAC(bt, ba)) if (stage == STAGE_2_MONITORING) pulse.addBeat(bt, ba); }

  // ---- PVi and SDNN off while IRREGULAR RHYTHM or LOW PERFUSION shows ----
  { bool gOk = hrvPviOk();
    if (gatePrev && !gOk) {                       // the warning was already true for a while: drop that data
      unsigned long since = now - GATE_BACKOUT_MS;
      finger.dropRecent(since); pvi.dropSince(since);
      Serial.println(F(">>> PVi and SDNN OFF (IRREGULAR RHYTHM / LOW PERFUSION)."));
    } else if (!gatePrev && gOk) Serial.println(F(">>> PVi and SDNN on again (collecting afresh)."));
    gatePrev = gOk;
    finger.setQualityGate(gOk); }

  // ---- pressing too hard (saturated) / no pulse ----
  faultTooHard = finger.sensorOk() && finger.rawIR() > SATURATION_IR_THRESHOLD;
  faultNoPulse = noPulse.update(fp && !faultTooHard && finger.pulseCheckActive(), finger.typicalAmp(), now, finger.dcBaseline());
  if ((faultTooHard || faultNoPulse) && now - lastPressureWarnMs >= PRESSURE_WARN_PERIOD_MS) {
    lastPressureWarnMs = now;
    Serial.println(faultTooHard ? F(">>> Sensor saturated -- pressing too hard.")
                                : F(">>> Contact but no pulse for 10 s -- ease pressure or reposition the finger."));
  }

  buttonUpdate(now);
  handleSerial(now);

  // ---- Stage 1 -> READY when the 5 min baseline is done and SDNN is valid (or cannot be: PVi/SDNN off,
  //      or BASELINE_MAX_MS passed) ----
  if (stage == STAGE_1_BASELINE && baselineTimerRunning) {
    unsigned long el = now - baselineStartMs;
    bool timeUp = el >= cfgBaselineDurationMs();
    bool sdnnOk = finger.hrvValid() || !hrvPviOk() || el >= cfgBaselineMaxMs();
    if (timeUp && finger.readyForBaseline() && sdnnOk) lockBaseline(now);
    else if (timeUp && now - lastBaselineWarnMs >= 5000UL) {
      lastBaselineWarnMs = now;
      Serial.print(F("Baseline time is up, waiting for ")); Serial.print(finger.readyForBaseline() ? F("a valid 5 min SDNN (cover ") : F("clean beats ("));
      if (finger.readyForBaseline()) { Serial.print((int)(finger.hrvCover() * 100.0f + 0.5f)); Serial.println(F("%) -- keep the hand still.")); }
      else { Serial.print(finger.validBeats()); Serial.print('/'); Serial.print(cfgBaselineMinBeats()); Serial.println(F(") -- check finger contact.")); }
    }
  }

  // ---- READY 30 min without T0: start Stage 2 automatically (nurse can correct for 15 min) ----
  if (stage == STAGE_WAIT_T0 && readySinceMs && now - readySinceMs >= cfgT0AutoMs()) {
    startT0(now, true); showToast(S_AUTO_T0, now);
  }

  // ---- READY but T0 not set: flashing prompt (no sound: only L3 and technical alerts beep) ----
  if (stage == STAGE_WAIT_T0 && readySinceMs && (long)(now - nextRemindMs) >= 0) {
    nextRemindMs += cfgT0RemindMs();
    Serial.print(F(">>> REMINDER: T0 not set ")); Serial.print((now - readySinceMs) / 60000UL);
    Serial.println(F(" min after READY -- hold the button 1 s when the pump starts."));
  }

  // ---- alarms: L3 (red, short beeps) and technical (blue, long beeps) ----
  sigPoor.update(now, stage == STAGE_2_MONITORING, finger.cleanNow() && sqiWin.usable, pulse.lastValidMs, pulse.signalOk(now), cfgSignalPoorMs());   // no valid pulse window for 5 min
  if (sigPoor.justSet) Serial.println(F(">>> SIGNAL POOR -- monitoring paused."));
  if (sigPoor.justCleared) Serial.println(F(">>> SIGNAL POOR cleared."));
  // sensor faults count in every stage: sensor lost at once, finger off / pressing too
  // hard / no pulse once a finger has been on this session (not before the patient is connected)
  uint8_t fc = stage == STAGE_ENDED ? 0 : faultCode();        // session ended: no alarms
  if (fc && (fc == 1 || sessionFingerSeen)) { if (!faultSinceMs) faultSinceMs = now ? now : 1; }
  else faultSinceMs = 0;
  bool techCond = (stage == STAGE_2_MONITORING && sigPoor.poor) || (faultSinceMs && now - faultSinceMs >= cfgTechAlarmMs());
  // USB cable present? (divider on PIN_VBUS_SENSE). Alarms in every stage except ENDED; it never starts at boot.
  {
    bool usbRaw = !simUsbLost;
#if PWR_SENSE_ENABLED
    usbRaw = usbRaw && digitalRead(PIN_VBUS_SENSE) == HIGH;
#endif
    bool wasLost = usb.lost();
    usb.update(usbRaw, now, PWR_LOSS_MS, PWR_BACK_MS);
    if (usb.lost() && !wasLost) Serial.println(F(">>> POWER LOST: USB cable removed, running on battery."));
    if (!usb.lost() && wasLost) Serial.println(F(">>> USB power back."));
    pwrGate.update(usb.lost() && stage != STAGE_ENDED, now);
    if (!usb.lost()) pwrGate.reset();                          // cable back: forget the cooldown
    if (pwrGate.justRang) Serial.println(F(">>> POWER ALARM: hold the button 2 s to dismiss."));
  }
  l3Gate.update(stage == STAGE_2_MONITORING && (pulse.on || (RBV_TRIGGERS_L3 && rbvEst.idhSoon())), now);
  techGate.update(techCond, now);
  btnGate.update(stage != STAGE_ENDED && btnStable && now - btnPressMs >= BTN_STUCK_MS, now);
  if (btnGate.justRang) Serial.println(F(">>> TECHNICAL ALARM: BUTTON STUCK -- release the button."));
  if (l3Gate.justRang) {
    Serial.print(F(">>> L3 ALARM (")); Serial.print(pulse.on ? F("pulse size") : F("RBV"));
    Serial.println(F(") -- check blood pressure now. Hold the button 2 s to dismiss."));
  }
  if (techGate.justRang) { Serial.print(F(">>> TECHNICAL ALARM: ")); const char *f = faultText(now); Serial.println(*f ? f : "SIGNAL POOR"); }
  bool buzz;
  if (l3Gate.ringing) buzz = l3Gate.phaseOn(now, BEEP_L3_ON_MS, BEEP_L3_OFF_MS);
  else if (techGate.ringing) buzz = techGate.phaseOn(now, BEEP_TECH_ON_MS, BEEP_TECH_OFF_MS);
  else if (btnGate.ringing) buzz = btnGate.phaseOn(now, BEEP_TECH_ON_MS, BEEP_TECH_OFF_MS);
  else if (pwrGate.ringing) buzz = pwrGate.phaseOn(now, BEEP_PWR_ON_MS, BEEP_PWR_OFF_MS);
  else buzz = beeper.on(now);
  buzzSet(buzz);

  // ---- sensor temperature, every 10 s (serial only) ----
  { static unsigned long lastTempMs = 0;
    if (finger.sensorOk() && now - lastTempMs >= TEMP_LOG_MS) { lastTempMs = now; finger.pollTemperature(); } }

  // ---- once a second: RBV + summary line ----
  if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = now;
    if (stage == STAGE_2_MONITORING) {            // L3 pulse size (once a second)
      bool wasRef = pulse.refSet, wasOn = pulse.on;
      pulse.tick(now, finger.baselineHighRisk());
      if (!wasRef && pulse.refSet) { Serial.print(F(">>> Pulse size reference = ")); Serial.print(pulse.ref, 1); Serial.print(F(" (median AC of ")); Serial.print(pulse.refN); Serial.println(F(" kept beats).")); saveSnapshot(now); }
      if (pulse.on != wasOn) { Serial.print(pulse.on ? F(">>> L3 pulse size ON, m=") : F(">>> L3 pulse size off, m=")); Serial.println(pulse.m, 2); saveSnapshot(now); }
    }
    if (stage != STAGE_ENDED) {                   // PVi reference, tracking and L2 (once a second)
      bool wasRef = pvi.refSet, wasL2 = pvi.l2On;
      bool pv = fp && finger.pviValid(now) && hrvPviOk() && !imuMovingNow(now);
      bool due = stage == STAGE_2_MONITORING && (pviForceDue || now - stage2StartMs >= cfgCheckpointMs());
      pvi.tick(now, pv, finger.currentPVi(), due);
      if (!wasRef && pvi.refSet) { Serial.print(F(">>> PVi reference = ")); Serial.print(pvi.ref, 1); Serial.print(F(" (median of the first ")); Serial.print(pvi.refN); Serial.println(F(" valid values).")); saveSnapshot(now); }
      if (pvi.l2On != wasL2) { Serial.print(pvi.l2On ? F(">>> AMBER-ORANGE: L2 SET, dPVi%=") : F(">>> L2 cleared, dPVi%=")); Serial.println(pvi.dPct(), 1); saveSnapshot(now); }
    }
    rbvEst.tick(now);
    RbvEvent ev = rbvEst.takeEvent();
    if (ev != RBV_EVT_NONE) saveSnapshot(now);
    if (ev == RBV_EVT_BASE_LOCKED) {
      Serial.print(F(">>> RBV: Hb0 = ")); Serial.print(rbvEst.hb0(), 2);
      Serial.print(F(" g/dL from ")); Serial.print(rbvEst.baseCount()); Serial.println(F(" windows. RBV = 100% from here."));
    } else if (ev == RBV_EVT_L3_SET || ev == RBV_EVT_L3_CLEAR) {
      Serial.print(ev == RBV_EVT_L3_SET ? F(">>> L3 SET") : F(">>> L3 cleared"));
      Serial.print(rbvEst.simActive() ? F(" (SIM): RBV=") : F(": RBV=")); Serial.print(rbvEst.rbv(), 1);
      Serial.print(F("% rate=")); Serial.print(rbvEst.rate(), 1); Serial.println(F("%/h"));
    }
    if (rbvEst.waitingForBaseline(now) && now - lastRbvWaitMs >= 10000UL) {
      lastRbvWaitMs = now;
      Serial.print(F("RBV baseline due -- waiting for valid windows (")); Serial.print(rbvEst.baseCount());
      Serial.print('/'); Serial.print(cfgRbvBaselineMinWin()); Serial.println(F(")."));
    }
    printTelemetry(now);
  }

  // ---- saved session: every 60 s while READY or monitoring ----
  if ((stage == STAGE_WAIT_T0 || stage == STAGE_2_MONITORING) && now - lastSnapMs >= SNAPSHOT_MS) saveSnapshot(now);

  // ---- screen: draw into RAM, then send one 15-row strip per loop pass ----
  if (canvas) {
    bool fast = alarmRinging() || btnStable || btnFsm.pending || btnFsm.shutPending || btnFsm.clicks || (long)(toastUntilMs - now) > 0 ||
                stage == STAGE_WAIT_T0;      // green READY pulse
    if (pushRow < 0 && now - lastDrawMs >= (fast ? DISPLAY_FAST_MS : DISPLAY_REDRAW_MS)) {
      lastDrawMs = now; drawFrame(now); pushRow = 0;
    }
    pushStrip();
  }
}
