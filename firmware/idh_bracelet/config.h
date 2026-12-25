#pragma once
// ---------------------------------------------------------------------------
// config.h -- pins, alarm thresholds, timings and demo-mode values.
// Every number you might want to tune is here. DEMO_ values are used while
// demo mode ('d') is on; the cfg...() functions at the bottom pick between them.
// ---------------------------------------------------------------------------
#include <stdint.h>

// ---- Pins (Seeed XIAO ESP32C3; the numbers are GPIO numbers, the D labels are in brackets) ----
// Arduino IDE: keep "USB CDC On Boot: Enabled". With it off, Serial uses UART0 on
// GPIO20/21 (D7/D6) and the button on D7 would see serial data.
// Not used on purpose: GPIO8 (D8) and GPIO9 (D9, BOOT button) are boot-strapping pins, and
// GPIO21 (D6, TX) carries boot messages.
#define PIN_SDA      6     // [D4] MAX30102 + BMI160 (shared finger cable); the board's default I2C
#define PIN_SCL      7     // [D5]
#define PIN_BUTTON   5     // [D3] to GND, internal pull-up. Must be GPIO2-5: only those can wake the chip from shutdown
#define PIN_BUZZER   10    // [D10] HIGH = on: 330 ohm to S8050 base, 3 V active buzzer on the collector
#define PIN_TFT_SCK  3     // [D1] ST7789 "SCL" (SPI clock)
#define PIN_TFT_MOSI 4     // [D2] ST7789 "SDA" (SPI data)
#define PIN_TFT_DC   20    // [D7]
#define PIN_TFT_CS   (-1)  // module has no CS pin
#define PIN_VBUS_SENSE 8   // [D8] USB-present sensor: 5V pad -> 220 ohm -> D8 -> 330 ohm -> GND (about 3.0 V when USB is in, 0 V when out)
#define PWR_SENSE_ENABLED 1  // 0 = divider not fitted: no power-loss alarm (the pin would float)
#define PIN_TFT_BLK  21    // [D6] TFT BLK: high = backlight on, low in shutdown (output only). (-1 = BLK not wired: backlight stays lit in shutdown)
#define PIN_TFT_RST  2     // [D0] TFT RES (hardware reset). Also fine if RES is jumpered to VCC instead
#define I2C_HZ       100000UL

// ---- TFT: 1.3 in ST7789, 240 x 240, 7 pins, no CS ----
#define TFT_NATIVE_W   240
#define TFT_NATIVE_H   240
#define TFT_ROTATION   0          // 0-3 at first boot; 3 quick taps turn it 90 degrees (saved in flash)
#define TFT_SPI_HZ     20000000UL // 20 MHz is safe on breadboard wires; try 40000000 once soldered
#define TFT_SPI_MODE_NUM 3        // no-CS modules need SPI mode 3
#define TFT_CHUNK_ROWS 15         // rows sent per loop pass (keeps the 100 sps sensor read on time)

// ---- Screen language at first boot: 0 = English, 1 = Bahasa Indonesia ----
// 5 quick presses switch it at any time; the choice is kept in flash.
#define UI_LANG_ID   0

// ---- Buzzer (active buzzer: on / off patterns) ----
#define BUZZER_ENABLED   1        // 0 = mute on the bench
#define BEEP_L3_ON_MS    500      // L3: short beeps until dismissed
#define BEEP_L3_OFF_MS   500
#define BEEP_TECH_ON_MS  1000     // technical problem: long beeps until dismissed
#define BEEP_TECH_OFF_MS 1000

// ---- Button (acts on release) ----
#define BTN_DEBOUNCE_MS        30UL
#define BTN_ACTION_MS          1000UL   // hold 1-3 s: arm T0 / start T0 (Stage 1 / WAIT_T0)
#define BTN_DISMISS_MS         2000UL   // alarm ringing: hold 2 s to dismiss
#define BTN_NEWPATIENT_MS      3000UL   // hold 3 s, release, then double-click
#define BTN_CONFIRM_WINDOW_MS  5000UL   // time allowed for the double-click
#define BTN_CLICK_GAP_MS       500UL    // clicks closer than this belong to one series
#define BTN_LANG_CLICKS        5        // 5 quick clicks: switch language
#define BTN_ROTATE_CLICKS      3        // 3 quick clicks: turn the screen 90 degrees
#define BTN_STUCK_MS          10000UL   // held this long = stuck or something resting on it -> blue alert
#define BTN_SHUTDOWN_MS        6000UL   // hold 6 s, release, then hold 6 s again: shut down
#define BTN_SHUTDOWN_WINDOW_MS 10000UL  // time allowed for the second 6 s hold
#define BTN_TOAST_MS           2000UL   // CANCELLED / language / new patient message

// ---- Alarms ----
#define ALARM_COOLDOWN_MS      (10UL * 60UL * 1000UL)  // after a dismiss: silent this long, then rings again if still true
#define DEMO_ALARM_COOLDOWN_MS 30000UL
#define PWR_LOSS_MS            2000UL   // USB must be gone this long before the power alarm starts (a loose plug flicker is ignored)
#define PWR_BACK_MS            1000UL   // USB must be back this long to count as restored
#define BEEP_PWR_ON_MS         800      // power alarm: long beeps
#define BEEP_PWR_OFF_MS        1200
#define T0_REMIND_MS           (5UL * 60UL * 1000UL)  // READY but T0 not set: flashing prompt every 5 min (no beep)
#define DEMO_T0_REMIND_MS      30000UL
#define T0_AUTO_MS             (30UL * 60UL * 1000UL) // READY this long without T0 -> AUTO T0
#define DEMO_T0_AUTO_MS        90000UL
#define T0_FIX_MS              (15UL * 60UL * 1000UL) // after AUTO T0: a 1 s hold re-sets T0 at the real pump start
#define DEMO_T0_FIX_MS         60000UL
#define READY_PULSE_MS         3000UL                 // green READY screen: one slow pulse every 3 s

// ---- Amber warnings (screen only, no sound) ----
// Irregular rhythm: over the last IRR_WINDOW intervals, RMSSD / mean interval > 0.1 AND
// turning point ratio 0.54-0.77 (Dash et al., 2009). Window of 64 as in Lee et al. (2012).
#define IRR_WINDOW             64
#define IRR_NRMSSD_MIN         0.10f
#define IRR_TPR_LO             0.54f
#define IRR_TPR_HI             0.77f
#define IRR_SET_MS             30000UL   // condition true this long -> warning on
#define IRR_CLEAR_MS           60000UL   // condition false this long -> warning off
// Low perfusion (Stage 2): PI below LOWPERF_FRAC x the PI at T0 while beats are still
// clear. 50 % is a starting point, NOT a validated cut-off (no source found).
#define LOWPERF_FRAC           0.50f
#define LOWPERF_CLEAR_FRAC     0.60f
#define LOWPERF_HOLD_MS        60000UL
#define DEMO_LOWPERF_HOLD_MS   10000UL

// ---- Watchdog + saved session ----
#define WDT_TIMEOUT_S          8         // loop stuck this long -> chip restarts itself
#define CRASH_LIMIT            3         // this many crash restarts in a row -> DEVICE FAULT screen
#define CRASH_STABLE_MS        (5UL * 60UL * 1000UL)  // running this long clears the crash count
#define SNAPSHOT_MS            60000UL   // session saved to flash every 60 s and at key events
#define NOTICE_MS              60000UL   // RESTARTED / POWER WAS LOST shown this long
#define TECH_ALARM_MS          60000UL  // any stage: a sensor fault this long -> technical alarm (blue)
#define DEMO_TECH_ALARM_MS     10000UL

// ===========================================================================
// ALARM THRESHOLDS (Sid's cutoffs)
//   L1, Stage 1 baseline:  PI <= 1.8  OR  SDNN (5 min) <= 24 ms  (SDNN only if valid)
//   L2, from T+60 min:     dPVi% > 23.53 (a rise only), tracked every second
//   L3, Stage 2:           RBV falling faster than 6.5 %/h for 5 min, and at
//                          least 1 point below 100 %
// Bench note: this sensor reads PI about 0.2-1.3, so L1 flags on PI every time
// until the 1.8 cutoff is recalibrated for the MAX30102.
// ===========================================================================
#define THRESH_PPI_MAX          1.8f
#define THRESH_HRV_SDNN_MIN     24.0f
#define THRESH_DPVI_PERCENT     23.53f
#define RBV_ALERT_RATE_PER_HR   6.5f
#define RBV_ALERT_MIN_DROP      1.0f

// ---- Session timing (real / demo) ----
// Baseline = one SDNN recording: the standard short-term HRV recording is 5 min
// (Task Force of the ESC and NASPE, 1996). Lock waits for a valid SDNN, up to BASELINE_MAX_MS.
#define BASELINE_DURATION_MS       HRV_WINDOW_MS
#define DEMO_BASELINE_DURATION_MS  (10UL * 1000UL)
#define BASELINE_MAX_MS            (10UL * 60UL * 1000UL)
#define DEMO_BASELINE_MAX_MS       (40UL * 1000UL)
#define BASELINE_MIN_BEATS         30       // clean intervals needed to lock (max HRV_BUFFER_LEN)
#define DEMO_BASELINE_MIN_BEATS    8
#define STAGE2_CHECKPOINT_MS       (60UL * 60UL * 1000UL)   // L2 is judged from T+60 on ('c' forces it)
#define DEMO_STAGE2_CHECKPOINT_MS  (20UL * 1000UL)
#define CLEAN_GAP_MS               3000UL   // "clean" = a clean beat at least this often
#define WARMUP_BEATS               15       // beats after contact kept out of PI/PVi/HRV
#define DEMO_WARMUP_BEATS          10

// ---- SIGNAL POOR (also raises the technical alarm) ----
#define SIGNAL_POOR_MS          300000UL  // Stage 2: no clean signal / no RBV window this long
#define DEMO_SIGNAL_POOR_MS     20000UL
#define SIGNAL_POOR_CLEAR_MS    30000UL

// ---- PVi: (PImax - PImin) / PImax x 100 per 10 s window, median over 60 s ----
#define PVI_WINDOW_MS             60000UL
#define DEMO_PVI_WINDOW_MS        30000UL
#define PVI_SUBWINDOW_MS          10000UL
#define DEMO_PVI_SUBWINDOW_MS     10000UL
#define PVI_MAX_SUBWINDOWS        12
#define PVI_MIN_BEATS_PER_WINDOW  3
// A PVi window needs at least half of its 10 s sub-windows to hold 3+ beats.
// PVi reference = median of the FIRST PVI_REF_SAMPLES valid PVi values (1 per s) after the
// finger goes on: about 3 min of good signal, collected during the baseline. It does not depend
// on the T0 button. A value counts only when PVi is on (no IRREGULAR RHYTHM / LOW PERFUSION),
// the hand is still and the signal is clean. Never reached (e.g. irregular rhythm all session):
// no reference, PVi and L2 stay off; L1 (PI only) and L3 still work.
#define PVI_REF_SAMPLES           120
#define DEMO_PVI_REF_SAMPLES      8
// Tracked PVi = median of the valid values over the last PVI_TRACK_MS (needs PVI_TRACK_MIN).
// dPVi = tracked PVi against the reference, updated every second. From T+60 L2 follows it:
// on above THRESH_DPVI_PERCENT, off again PVI_L2_HYST points below it.
#define PVI_TRACK_MS              300000UL
#define DEMO_PVI_TRACK_MS         20000UL
#define PVI_TRACK_MIN             60
#define DEMO_PVI_TRACK_MIN        5
#define PVI_L2_HYST               5.0f
#define PVI_TRACK_MAX             320      // buffer: 1 value per s for PVI_TRACK_MS
// When IRREGULAR RHYTHM or LOW PERFUSION switches on it was true for a while already: PVi and
// SDNN data from the last GATE_BACKOUT_MS is thrown away.
// L3 pulse size (Solem et al., 2010; Sandberg et al., 2014). Per kept beat AC_b = peak to
// trough of the band-passed IR signal. AC_ref = median AC_b over the first 5 min after T0
// (5 min from Solem; the median of beats is our own choice). x_b = min(AC_b / AC_ref, 1)
// (cap at 1, Sandberg). Every PS_EVAL_MS: m = median of x_b over the last 5 min, valid only
// if the kept beats cover at least PS_MIN_COVERAGE of that window (own). L3 on when m < PS_ON
// (Solem used 0.57 to 0.65, Sandberg 0.6), PS_ON_L1 if L1 is set (own). Off when m stays above
// PS_OFF for PS_OFF_SUSTAIN_MS (own hysteresis). First possible L3 about T0 + 7.5 min.
#define PS_REF_MS             (5UL * 60UL * 1000UL)
#define DEMO_PS_REF_MS        20000UL
#define PS_WINDOW_MS          (5UL * 60UL * 1000UL)
#define DEMO_PS_WINDOW_MS     20000UL
#define PS_EVAL_MS            10000UL
#define DEMO_PS_EVAL_MS       2000UL
#define PS_MIN_COVERAGE       0.5f
#define PS_ON                 0.60f
#define PS_ON_L1              0.65f     // own
#define PS_OFF                0.70f     // own
#define PS_OFF_SUSTAIN_MS     (2UL * 60UL * 1000UL)   // own
#define DEMO_PS_OFF_SUSTAIN_MS 6000UL
#define PS_REF_MIN_BEATS      100       // own: reference needs this many kept beats (window runs on until it has them)
#define DEMO_PS_REF_MIN_BEATS 8
#define PS_MAX_GAP_MS         2000UL    // own: a gap between kept beats counts as at most this much coverage
#define PS_EVAL_MIN_BEATS     5         // own: a 10 s evaluation with this many new kept beats is a valid pulse window
#define PS_SIGNAL_OK_MS       60000UL   // own: signal ok again if a valid pulse window was seen in the last minute
#define PS_BEAT_MAX           1024      // beats kept (5 min at up to 200 bpm)
#define PS_SNAP_BINS          30        // flash snapshot keeps the x_b history as 30 bins of 10 s
// RBV can also raise L3 (rate under -6.5 %/h). The Hb model is experimental: set 0 to switch it off.
#define RBV_TRIGGERS_L3       1
#define TEMP_LOG_MS           10000UL    // MAX30102 die temperature read, serial only (cold hand check)
#define GATE_BACKOUT_MS           90000UL

// ---- MAX30102 ----
#define LED_BRIGHTNESS   0x3F     // aim for raw IR 60,000-150,000 with a finger on
#define FINGER_PRESENT_IR_THRESHOLD_ON   30000L
#define FINGER_PRESENT_IR_THRESHOLD_OFF  27000L
#define SATURATION_IR_THRESHOLD          260000L   // ADC ceiling is 262143: pressing too hard

// ---- SDNN: standard 5 min recording ----
// SDNN = standard deviation of all kept beat intervals in the last HRV_WINDOW_MS. Shown and used
// (L1) only when the recording has run for the full window AND the kept intervals add up to at
// least HRV_MIN_COVER of it (movement, bad beats and the PVi/SDNN-off periods leave gaps).
#define HRV_WINDOW_MS        300000UL
#define DEMO_HRV_WINDOW_MS   20000UL
#define HRV_MIN_COVER        0.80f
#define HRV_MAX_N            1024      // intervals buffered (5 min at up to 205 bpm)

// ---- Beat detection ----
#define BEAT_REFRACTORY_MS   300UL
#define IBI_MIN_MS           300UL     // 200 bpm
#define IBI_MAX_MS           2000UL    // 30 bpm
#define HRV_BUFFER_LEN       60        // recent intervals: plausibility gate + clean-beat count (SDNN has its own window)
#define BPM_EMA_ALPHA        0.3f
#define IBI_MEDIAN_N         7         // interval gate: within [0.7, 1.5] x median of last 7
#define IBI_GATE_LO          0.7f
#define IBI_GATE_HI          1.5f
#define IBI_REJECT_RESET_COUNT   3     // 3 rejected intervals that agree (max/min <= 1.3) -> restart history
#define IBI_REJECT_RESET_SPREAD  1.3f
#define SPURIOUS_AMP_FRAC    0.85f     // early AND smaller than this x typical = bump inside a pulse
#define MIN_BEAT_AMP_FRAC    0.5f      // after warm-up, peaks below this x typical are ignored
#define STALL_TIMEOUT_MS     5000UL    // no beat this long with contact -> reset the detector

// ---- Motion blanking (beats ignored MOTION_BLANK_MS after a trigger) ----
#define MOTION_X_AMP          3.0f     // light jump > 3 x typical beat
#define MOTION_SETTLE_BEATS   15
#define MOTION_DEV_FRAC       0.04f    // or light jump > 4 % of the light level
#define MOTION_BLANK_MS       6000UL
#define MOTION_MAX_BLANK_MS   15000UL  // safety valve for a wrong beat-size estimate
#define CONTACT_SETTLE_MS     4000UL   // after contact: light triggers off, fast DC tracking
#define CONTACT_SETTLE_MAX_MS 10000UL
#define DC_ALPHA              0.005f   // ~2 s at 100 sps
#define DC_ALPHA_FAST         0.05f    // ~0.2 s while settling / blanked

// ---- BMI160 accelerometer: hand moving -> same blanking ----
#define IMU_ENABLED     1
#define IMU_ADDR        0x68      // SAO to GND; 0x69 (SAO open / 3.3 V) is tried automatically
#define IMU_READ_MS     20UL      // 50 Hz
#define IMU_TAU_MS      1000UL
#define IMU_MOTION_MG   98.0f     // rough movement: 1 s average above the light-to-moderate activity
                                  // cut-point for wrist-worn accelerometers in older adults
                                  // (Fraysse et al., 2021). Smaller movement is allowed.
#define IMU_AVG_MS      1000UL    // averaging window for the movement level
// Per-pulse decision (see IDH Bracelet ML Movement Handoff):
//   movement >= IMU_HEAVY_MG                -> discard
//   jump > 3 x normal beat (any movement)   -> discard (light rule above, blanks 6 s)
//   moving (IMU_MOTION_MG .. heavy)         -> keep only if r >= TPL_CORR_MIN
//   still, r >= TPL_CORR_MIN                -> keep, update template
//   still, r <  TPL_CORR_MIN                -> keep, flag as odd shape (likely real), no update
// r = Pearson correlation of the pulse (onset to onset, resampled to TPL_LEN points)
// with the template (Lim et al., 2018 adaptive template; 0.86 from Orphanidou et al., 2015).
#define IMU_HEAVY_MG    300.0f    // own choice: just above the highest dataset optimum, 280 mg (Mula et al., 2023)
#define TPL_LEN         32        // points per resampled pulse (own choice)
#define TPL_CORR_MIN    0.86f     // Orphanidou et al. (2015), as in Charlton's RRest
#define TPL_INIT_BEATS  10        // template = average of the first 10 clean still beats (own choice)
#define TPL_UPDATE_W    0.1f      // running-average weight of each new kept pulse
#define PULSE_MIN_SAMP  25        // onset to onset 0.25-2 s at 100 Hz, else no shape
#define PULSE_MAX_SAMP  200
#define SHAPE_BAD_BLANK_MS 300UL  // a discarded pulse marks its samples bad for RBV
// 10 s window check on kept beats (Orphanidou et al., 2015): usable if HR 40-180 bpm and
// no gap between kept beats over 3 s. An unusable window counts toward SIGNAL POOR.
#define SQI_WIN_MS      10000UL
#define SQI_MAX_GAP_MS  3000UL
#define SQI_HR_MIN      40.0f
#define SQI_HR_MAX      180.0f
#define IMU_HOLD_MS     2000UL
#define IMU_RETRY_MS    10000UL
#define IMU_FAIL_LIMIT  10

// ---- NO PULSE: steady contact but pulse size stays tiny for 10 s ----
#define OCCLUSION_CHECK_MS       10000UL
#define OCCLUSION_AMP_FLOOR      10.0f    // counts
#define OCCLUSION_PI_FLOOR       0.1f     // or % of the light level, whichever is higher
#define PRESSURE_WARN_PERIOD_MS  5000UL

// ---- RBV from finger PPG ----
#define RBV_BASELINE_MS             (3UL * 60UL * 1000UL)   // Hb0 = median Hb over this long after T0
#define DEMO_RBV_BASELINE_MS        (20UL * 1000UL)
#define RBV_BASELINE_MIN_WINDOWS    20
#define DEMO_RBV_BASELINE_MIN_WINDOWS 2
#define RBV_SMOOTH_WINDOWS          12      // Hb(t) = median of the last 12 windows (~1 min)
#define RBV_SMOOTH_MIN              6
#define DEMO_RBV_SMOOTH_MIN         3
#define RBV_RATE_WINDOW_MS          (20UL * 60UL * 1000UL)  // slope of RBV over 20 min
#define DEMO_RBV_RATE_WINDOW_MS     (60UL * 1000UL)
#define RBV_RATE_MIN_POINTS         30
#define DEMO_RBV_RATE_MIN_POINTS    8
#define RBV_POINT_SPACING_MS        10000UL
#define DEMO_RBV_POINT_SPACING_MS   2000UL
#define RBV_ALERT_CONFIRM_MS        (5UL * 60UL * 1000UL)
#define DEMO_RBV_ALERT_CONFIRM_MS   10000UL
#define RBV_POINTS_MAX              160
#define RBV_BASE_MAX                64
#define RBV_SIGNAL_OK_MS            30000UL
#define RBV_WINDOW_MIN_MS           3500UL  // a 5 s window must span 3.5-8 s of real time
#define RBV_WINDOW_MAX_MS           8000UL
#define RBV_MIN_CLEAN_BEATS         2
#define RBV_HB_MIN                  5.0f
#define RBV_HB_MAX                  20.0f

// ---- Output ----
#define TELEMETRY_PERIOD_MS  1000UL
#define DISPLAY_REDRAW_MS    250UL
#define DISPLAY_FAST_MS      100UL   // while an alarm flashes or the button is held
#define DEMO_MODE_AT_BOOT    0
#define RAW_AT_BOOT          0     // 1 = start with raw capture on

// ===========================================================================
// Demo-mode switch (g_demoMode lives in idh_bracelet.ino)
// ===========================================================================
extern bool g_demoMode;
#define CFG(real, demo) (g_demoMode ? (demo) : (real))
inline unsigned long cfgBaselineDurationMs() { return CFG(BASELINE_DURATION_MS, DEMO_BASELINE_DURATION_MS); }
inline uint8_t       cfgBaselineMinBeats()   { return CFG(BASELINE_MIN_BEATS, DEMO_BASELINE_MIN_BEATS); }
inline unsigned long cfgCheckpointMs()       { return CFG(STAGE2_CHECKPOINT_MS, DEMO_STAGE2_CHECKPOINT_MS); }
inline unsigned long cfgBaselineMaxMs()      { return CFG(BASELINE_MAX_MS, DEMO_BASELINE_MAX_MS); }
inline unsigned long cfgHrvWindowMs()        { return CFG(HRV_WINDOW_MS, DEMO_HRV_WINDOW_MS); }
inline uint16_t      cfgPviRefSamples()      { return CFG(PVI_REF_SAMPLES, DEMO_PVI_REF_SAMPLES); }
inline unsigned long cfgPsRefMs()            { return CFG(PS_REF_MS, DEMO_PS_REF_MS); }
inline unsigned long cfgPsWindowMs()         { return CFG(PS_WINDOW_MS, DEMO_PS_WINDOW_MS); }
inline unsigned long cfgPsEvalMs()           { return CFG(PS_EVAL_MS, DEMO_PS_EVAL_MS); }
inline unsigned long cfgPsOffSustainMs()     { return CFG(PS_OFF_SUSTAIN_MS, DEMO_PS_OFF_SUSTAIN_MS); }
inline uint16_t      cfgPsRefMinBeats()      { return CFG(PS_REF_MIN_BEATS, DEMO_PS_REF_MIN_BEATS); }
inline unsigned long cfgPviTrackMs()         { return CFG(PVI_TRACK_MS, DEMO_PVI_TRACK_MS); }
inline uint16_t      cfgPviTrackMin()        { return CFG(PVI_TRACK_MIN, DEMO_PVI_TRACK_MIN); }
inline unsigned long cfgPviWindowMs()        { return CFG(PVI_WINDOW_MS, DEMO_PVI_WINDOW_MS); }
inline unsigned long cfgPviSubwindowMs()     { return CFG(PVI_SUBWINDOW_MS, DEMO_PVI_SUBWINDOW_MS); }
inline unsigned long cfgWarmupBeats()        { return CFG(WARMUP_BEATS, DEMO_WARMUP_BEATS); }
inline unsigned long cfgAlarmCooldownMs()    { return CFG(ALARM_COOLDOWN_MS, DEMO_ALARM_COOLDOWN_MS); }
inline unsigned long cfgTechAlarmMs()        { return CFG(TECH_ALARM_MS, DEMO_TECH_ALARM_MS); }
inline unsigned long cfgT0RemindMs()         { return CFG(T0_REMIND_MS, DEMO_T0_REMIND_MS); }
inline unsigned long cfgT0AutoMs()           { return CFG(T0_AUTO_MS, DEMO_T0_AUTO_MS); }
inline unsigned long cfgT0FixMs()            { return CFG(T0_FIX_MS, DEMO_T0_FIX_MS); }
inline unsigned long cfgLowPerfHoldMs()      { return CFG(LOWPERF_HOLD_MS, DEMO_LOWPERF_HOLD_MS); }
inline unsigned long cfgSignalPoorMs()       { return CFG(SIGNAL_POOR_MS, DEMO_SIGNAL_POOR_MS); }
inline unsigned long cfgRbvBaselineMs()      { return CFG(RBV_BASELINE_MS, DEMO_RBV_BASELINE_MS); }
inline uint8_t       cfgRbvBaselineMinWin()  { return CFG(RBV_BASELINE_MIN_WINDOWS, DEMO_RBV_BASELINE_MIN_WINDOWS); }
inline uint8_t       cfgRbvSmoothMin()       { return CFG(RBV_SMOOTH_MIN, DEMO_RBV_SMOOTH_MIN); }
inline unsigned long cfgRbvRateWindowMs()    { return CFG(RBV_RATE_WINDOW_MS, DEMO_RBV_RATE_WINDOW_MS); }
inline uint16_t      cfgRbvRateMinPoints()   { return CFG(RBV_RATE_MIN_POINTS, DEMO_RBV_RATE_MIN_POINTS); }
inline unsigned long cfgRbvPointSpacingMs()  { return CFG(RBV_POINT_SPACING_MS, DEMO_RBV_POINT_SPACING_MS); }
inline unsigned long cfgRbvAlertConfirmMs()  { return CFG(RBV_ALERT_CONFIRM_MS, DEMO_RBV_ALERT_CONFIRM_MS); }
