idh_bracelet (plain hyphens only)

BUILD: compiles on ESP32 Arduino core 2.0.9 AND 3.3.12 (watchdog setup picks the right
  call for each core).

BOARD CHANGE: Seeed XIAO ESP32C3 (was ESP32-C3 SuperMini)
  - Only the pin numbers in config.h, the board name and the comments changed. No logic changed.
  - The sensor I2C lines moved from GPIO20/21 to the XIAO default I2C, D4 (GPIO6) SDA and D5 (GPIO7) SCL.
    So the I2C bus no longer shares pins with the serial port.
  - The three boot-strapping pins are not used on purpose: GPIO8 (D8), GPIO9 (D9, the BOOT button)
    and GPIO21 (D6, boot messages). GPIO2 (D0) is a strapping pin too, but it is used only as an
    output to the TFT RES, which does not change how the board boots.
  - Wiring is in the PINS block below. 3V3 powers the MAX30102, BMI160, TFT and buzzer. The XIAO runs
    from USB-C.
  - Compile: board XIAO_ESP32C3 on core 2.0.9 (USB CDC On Boot is Enabled by default for this board; keep it). NOT tested on the board.
  - bringup_test uses the same new pins.

POWER LOSS ALARM AND SHUTDOWN
  - USB cable removed for 2 s (PWR_LOSS_MS): blue flashing POWER LOST / ON BATTERY screen and
    long beeps (0.8 s on, 1.2 s off). Works in every stage except ENDED. Hold 2 s to dismiss, the
    same as the other alarms. After a dismiss it is silent for 10 min (30 s in demo), then beeps
    again if the cable is still out. When the cable is back for 1 s the alarm ends and its
    silence timer is forgotten. Priority on screen and buzzer: L3, sensor alarm, stuck button, power.
  - Needs a LiPo on the BAT pads (the board runs from it when USB goes). Without a battery the
    board simply switches off when the cable is pulled.
  - Sensing: 5V pad -> 220 ohm -> D8 -> 330 ohm -> GND gives about 3.0 V on D8 with USB in. Set
    PWR_SENSE_ENABLED 0 in config.h if the divider is not fitted (no power alarm then).
    Serial 'u' pretends the cable is out / back, for testing without unplugging.
  - SHUT DOWN: hold 6 s, release (SHUT DOWN? screen), hold 6 s again within 10 s. Works during
    an alarm. A hold of 2-6 s still dismisses / ends the session as before. Shutdown turns the
    screen and buzzer off, erases the saved session and goes into deep sleep. Pressing the button
    starts the device again as a new session.
  - Pin changes for this: button D7 -> D3 (GPIO5, wake from sleep only works on GPIO2-5), TFT DC
    D3 -> D7 (GPIO20), new D8 (GPIO8) USB sense. Add a 10k pull-up from D3 to 3V3 for a safe wake.
  - TFT backlight: wire TFT BLK to D6 (GPIO21, PIN_TFT_BLK in config.h). The firmware switches it on at boot and off in shutdown, so the screen is fully dark. If BLK is left unwired (PIN_TFT_BLK -1), the module keeps the backlight lit and shutdown only blanks the panel.
  - bringup_test uses the new pins and prints the USB sense level.

PULSE SIZE L3
  - L3 = pulse size OR RBV (RBV_TRIGGERS_L3 = 1 in config.h; set 0 to switch the RBV trigger off,
    RBV is still computed and shown). Both feed the same alarm: red flash, short beeps, CHECK PATIENT,
    2 s hold to dismiss, 10 min silence. No alarm, button or sound behaviour changed.
  - Per kept beat (after the motion gate and beat checks): AC_b = peak to trough of the band-passed
    IR signal. AC_ref = median AC_b over the first 5 min after T0 (Solem et al., 2010; median
    of beats is own). x_b = min(AC_b / AC_ref, 1) (Sandberg et al., 2014). Every 10 s: m = median
    x_b over the last 5 min, valid only if the kept beats cover at least 50% of the window (own; a
    gap between beats counts as at most 2 s). L3 on when m < 0.60 (Solem 0.57 to 0.65, Sandberg
    0.6), or m < 0.65 if L1 is set (own). Off when m stays above 0.70 for 2 min (own). An invalid
    window leaves the state as it is. No L3 before AC_ref is locked; the first possible L3 is about
    T0 + 7.5 min. The AC_ref window runs on past 5 min until it holds 100 kept beats (own).
    Beats in the first 5 min only build AC_ref; x_b starts after the lock.
  - PI (AC/DC x 100) is still computed and shown as before. LOW PERFUSION is unchanged and does not
    block L3. No amber pulse warning was added.
  - SIGNAL POOR now means: no clean signal for 5 min, or no valid pulse window for 5 min. A valid pulse
    window is a 10 s evaluation with at least 5 new kept beats (own). It was the RBV window.
  - Screens: the Stage 2 strip shows PULSE m (EN) / DENYUT m (ID) in place of the RBV rate; the L3
    screen shows m and RBV. Serial line: PS=m(ref AC) and PSSIM while the test command is on.
  - Test command (serial, Stage 2): q halves the pulse size of new beats (L3 about 2.5 min later when
    the history was normal), Q clears it. It is not saved and a new session clears it.
  - Flash snapshot keeps AC_ref, the L3 state and the x_b history as 30 bins of 10 s (median x,
    beats, coverage). After a restart the history is rebuilt from the bins, so m is close to
    (not exactly) its old value. Downtime is not counted into the window.
  - A new T0 or a new session clears AC_ref, the history and the L3 state.
  - READY reminder: flashing PUMP STARTED? prompt only, no beeps. AUTO T0 at 30 min is kept.
  - MAX30102 die temperature is read every 10 s and added to the serial line (T=). Not tested on hardware.
  - Constants (config.h): PS_REF_MS 5 min, PS_WINDOW_MS 5 min, PS_EVAL_MS 10 s, PS_MIN_COVERAGE 0.5,
    PS_ON 0.60, PS_ON_L1 0.65, PS_OFF 0.70, PS_OFF_SUSTAIN_MS 2 min, PS_REF_MIN_BEATS 100,
    PS_MAX_GAP_MS 2 s, PS_EVAL_MIN_BEATS 5, PS_SIGNAL_OK_MS 60 s, PS_BEAT_MAX 1024,
    PS_SNAP_BINS 30, RBV_TRIGGERS_L3 1 (each has a DEMO_ value where time matters).
  - Host tests: 1914 checks pass (1876 earlier plus the pulse size checks). ESP32-C3 compile OK on
    core 2.0.9; core 3.3.12 not re-checked.
  - Open: a finger re-placement in Stage 2 changes AC and can look like a fall. The ratio was found
    in hypotension-prone patients only (Solem et al., 2010). Nothing here is tested on hardware.

OLDER NOTES (_13)
CHANGES FROM _12 (PVi reliability, SDNN comparable)
  - SDNN is now the standard short recording: 5 min (Task Force of the ESC and NASPE 1996).
    Valid only when the 5 min are full and the kept intervals cover at least 80% of them.
    Shown as "SDNN 5m"; "--" until valid.
  - Baseline is now 5 min (was 2 min). It locks when the 5 min are up AND SDNN is valid
    (or PVi/SDNN are switched off, or 10 min have passed). Without a valid SDNN, L1 rests on
    PI alone.
  - PVi reference = median of the first 120 valid PVi values after the finger goes on
    (set during the baseline). It no longer depends on the T0 button; the old checkpoint
    and grace logic is gone.
  - PVi is tracked all the time: median of the valid values of the last 5 min. dPVi% is
    that against the reference. L2 turns on above 23.53%, off below 18.53% (5 point
    hysteresis), judged once per second from T+60 on seconds with a valid value.
  - PVi and SDNN are OFF while IRREGULAR RHYTHM or LOW PERFUSION shows: nothing is collected
    (shown "--"), and data of the last 90 s is dropped when the warning appears. They
    restart afresh when the warning clears.
  - LOW PERFUSION now also shows in READY (reference PI is set at baseline lock).
  - Session snapshot version 2 (PVi reference and L2 saved). An old snapshot is ignored.
  - Serial: telemetry shows SDNN5m (with cover), PVi, ref, dPVi%, gate. 'c' judges L2 now.
  - Host tests: new HrvWindow, PviTracker and gating tests (1876 checks pass).
  - NOT VERIFIED: the recording length behind the 24 ms SDNN cut-off (Mostafa et al.).
    Check the paper before relying on 24 ms at 5 min.

OLDER NOTES (_12)
CHANGES FROM _11 (PPG noise rule from the ML Movement Handoff, Step 1)
  - Heavy movement: >= 300 mg (1 s average) discards every pulse (was 1 g).
  - Moving (98-300 mg): a pulse is kept only if r >= 0.86 (Orphanidou et al. 2015) against
    the template (was 0.8).
  - Pulse = onset to onset, resampled to 32 points (was a fixed 400 ms upstroke).
    Template = average of the first 10 clean still beats, then a running average of
    kept still pulses with r >= 0.86. Reset only for a new patient.
  - Still hand, r < 0.86: kept and counted as odd (likely real), template not updated.
  - 10 s window check on kept beats: HR 40-180 bpm and no gap over 3 s, else it counts
    toward SIGNAL POOR. No max/min interval ratio rule.
  - Serial summary: r=, odd=, disc=, win=. Raw capture now ms,red,ir,mov.

OLDER NOTES (_11)
CHANGES FROM _10
  - READY screen: slow green pulse, READY FOR DIALYSIS, small HR / PI / SDNN. No sound;
    two short reminder beeps every 5 min. AUTO T0 at 30 min; a 1 s hold re-sets T0
    within 15 min of an AUTO T0.
  - END SESSION: hold 3 s, release, double-click. All alarms off (SESSION ENDED).
    The same gesture again starts a new patient. Serial 'e' ends the session.
  - Movement: while moving (98 mg - 1 g) a pulse is kept only if its shape matches the
    template of recent clean pulses; above 1 g everything is discarded (safety cap).
    Still hand: any pulse shape is kept (dialysis patients can have abnormal pulses).
  - Amber warnings, no sound: IRREGULAR RHYTHM (Dash et al. 2009 rule over 64 intervals),
    LOW PERFUSION (Stage 2, PI under 50 % of its T0 value for 60 s).
  - DEMO tag on screen in demo mode.
  - Hardware watchdog (8 s). Session saved to flash every 60 s + key events and resumed
    after a restart (RESTARTED) or power cut (POWER WAS LOST / TIMING MAY BE OFF).
    3 crash restarts in a row -> DEVICE FAULT screen.

OLDER NOTES (_10)
CHANGES FROM _9
  - One-page screen (details page removed). HR large, PI and RBV %, and a small strip
    that changes by stage: baseline SDNN + clean beats (L1), ready SDNN + PVi,
    monitoring RBV rate %/h + dPVi (L3, L2). Hb0 and signal state are on serial only.
  - Single tap now does nothing (no 0.5 s page delay).
  - 3 quick taps turn the screen 90 degrees (0, 90, 180, 270), saved in flash, with a
    SCREEN ROTATED toast and an arrow to the new top. Serial 'o' does the same.
    TFT_ROTATION in config.h is only the first-boot default now.
  - T0 reminder: READY but T0 not set -> two short beeps and the prompt flashes
    PUMP STARTED? every 5 min (30 s in demo). Reminder only: never starts T0 by itself.

OLDER NOTES (_9)
CHANGES FROM _8
  - Movement: only ROUGH movement pauses readings. Rough = accelerometer movement level
    above 98 mg averaged over 1 s (light-to-moderate activity cut-point for wrist-worn
    accelerometers in older adults, Fraysse et al., 2021). Small movement is allowed.
    While the accelerometer works, the sensitive "light level jumped 4 %" rule is off;
    the "jump > 3 x a normal beat" rule stays (signal unusable whatever the cause).
    Tune with IMU_MOTION_MG in config.h; the summary line shows mov=..mg live.
  - Blue alert BUTTON STUCK: button held 10 s (BTN_STUCK_MS). Stops when released;
    that release does nothing else.
  - Blue alert for finger off / pressing too hard / no pulse now works in every stage
    (60 s, once a finger has been on this session), not only in Stage 2.
    Sensor lost (MAX30102 not answering) for 60 s alerts in any stage.

OLDER NOTES (_8)
CHANGES FROM _7
  - Screen is the 1.3" ST7789 240x240 (was set for 1.14" 135x240). All screens re-laid out.
  - TFT RES on GPIO5 (hardware reset). Still works if RES is jumpered to VCC.
  - BMI160 found at 0x68 or 0x69, so SAO can go to GND or be left open.
  - SPI 20 MHz (safe on breadboard wires), mode 3 (confirmed on the real screen).
  - Bring-up test sketch in bringup_test/.

OLDER NOTES (_7)

WHAT CHANGED FROM _6
  - 1.14" ST7789 TFT (240x135, landscape) replaces the OLED. U8g2 removed.
  - 3V active buzzer through the S8050 (on/off only, no tone).
  - Pins moved to match the Cirkit layout.
  - New alarms, button gestures and screens (below).

PINS (Seeed XIAO ESP32C3) - see BOARD CHANGE above. All pins are in config.h.
  D0 (GPIO2)  TFT RES                D4 (GPIO6)  I2C SDA (BMI160 + MAX30102)
  D1 (GPIO3)  TFT SCL (SPI clock)    D5 (GPIO7)  I2C SCL
  D2 (GPIO4)  TFT SDA (MOSI)         D3 (GPIO5)  button, other leg to GND (+10k to 3V3)
  D7 (GPIO20) TFT DC                 D10 (GPIO10) 330 ohm -> S8050 base (buzzer)
  D8 (GPIO8)  USB sense (5V pad -> 220 ohm -> D8 -> 330 ohm -> GND)
  D6 (GPIO21) TFT BLK (optional)
  Not used: D9 (GPIO9, BOOT button). No CS.

ARDUINO SETUP
  Board: XIAO_ESP32C3 (core 2.0.x; compiled on 2.0.9).
  Tools > USB CDC On Boot: Enabled  <- REQUIRED, otherwise Serial uses GPIO20/21 and
  clashes with the TFT DC on D7.
  Libraries: Adafruit ST7735 and ST7789, Adafruit GFX, SparkFun MAX3010x (BMI160 is read
  directly over I2C, no library). Compiles to about 328 KB flash (25%), 24 KB RAM.

ARDUINO TABS
  idh_bracelet.ino  stages, button, screen drawing, buzzer, serial commands and output
  config.h          pins, thresholds, timings, demo values, screen and buzzer settings
  sensors.h         MAX30102 finger PPG + BMI160 accelerometer
  rbv.h             RBV estimator + Hb model
  logic.h           button state machine, alarm gates, beep patterns, screen text (EN / ID)

SCREEN (read by the nurse, landscape)
  Top bar     stage on the left; alert badges top right: L1 (yellow), L2 (orange),
              L3 (red, while silenced), ! (blue, technical alarm silenced).
  Centre      heart rate large, then PI and RBV.
  Bottom bar  hint for the next button action; fills while the button is held.
  Single tap  next page (PVi, dPVi, RBV rate, SDNN, Hb0, signal state).
  L3          whole screen flashes red at 1 Hz, short beeps 0.5 s on / 0.5 s off.
  Technical   whole screen flashes blue, long beeps 1 s on / 1 s off. Rings in Stage 2 on
              SIGNAL POOR, or when sensor error / pressing too hard / finger off /
              no pulse has lasted 60 s (10 s in demo).

BUTTON
  Hold 1 s, release       Stage 0/1 actions (arm T0, pump start) as before.
  Alarm ringing: hold 2 s Dismiss. Silent for 10 min (30 s in demo); the badge stays on.
                          After the cooldown it rings again if the problem is still there.
  Hold 3 s, release       NEW PATIENT? guide screen. Double-click within 5 s to confirm.
                          Holding or waiting 5 s cancels. Not available while ringing.
  Hold 6 s, release       SHUT DOWN? Hold 6 s again within 10 s to confirm. Any other press
                          or waiting 10 s cancels. Available while ringing.
  5 quick taps            Switch English / Bahasa Indonesia (saved, survives power off).
  Dots on the bottom bar show the tap count; release previews show what will happen.

SERIAL COMMANDS (115200)
  p  1 s press      x  2 s hold (dismiss)   u  USB out / back   l  switch language   n  new patient
  s  lock baseline  c  force T+60 check     d  demo mode on/off  r  raw capture
  h  RBV details    v / V  RBV simulation step / clear
  The once-a-second line now also has TECH= and PWR= (0 USB ok, 1 ringing, 2 on battery, dismissed); L3 and TECH show 0 off, 1 ringing, 2 silenced.

SERIAL OUTPUT (once a second, one line)
  t=37s beats=42 | BPM=72 PI=0.97 SDNN=13.6 PVi=25.1 dPVi%=0.0 RBV=100.0% rate=-- | L1=1 L2=0 L3=0 | ir=69814 red=62832 | STAGE2
  1. time and beats  2. alarm inputs  3. alarm flags  4. raw IR and red  5. stage
  The stage is followed by FINGER-OFF or SENSOR-LOST when there is a problem, SIM while
  'v' simulation is active, and DEMO in demo mode. RMSSD was removed (not used by any alarm).
  Removed from the line as not needed day to day: pviref, ack, amp, Hb, Hb0, baseline
  progress, chkpt, mov, clean, sigpoor. Events (baseline lock, T0, PVi reference, T+60
  result, Hb0 lock, L3 set/clear, SIGNAL POOR) still print as ">>>" lines when they happen,
  and 'h' prints the RBV details (Hb0, windows, last Hb values).

RAW CAPTURE ('r')
  Lines of ms,red,ir at 100 per second. The once-a-second line keeps printing with "# " in
  front, so ppg_idh.py (and most CSV readers set to skip comments) ignore it.

HOST TESTS (PC, g++, no Arduino), run from this folder:
  g++ -std=c++17 -O1 -Wall -DHOST_TEST -I host_tests -I idh_bracelet host_tests/tests.cpp -o tests && ./tests
  Result on this version: 2138 checks passed, 0 failed.

RETRAINING THE HB MODEL
  python3 training/train_hb_model.py DATA_DIR hb_model.h, then paste the #define / static const
  lines from hb_model.h into the "Hb model" block at the top of rbv.h.

NOT VERIFIED ON HARDWARE
  - Power alarm: divider level on D8 (HIGH needs above about 2.5 V), 5V pad really drops with the cable out.
  - Shutdown: wake from deep sleep by the button on D3 (pull-up held in sleep; add the 10k if it wakes by itself
    or never), current drawn while asleep.
  Compiled for the ESP32-C3 (core 2.0.9) with no errors, but not run on the board. Check:
  - Screen noise or garbage: TFT_SPI_HZ is 20 MHz; try 10000000.
  - Blank screen: try TFT_SPI_MODE_NUM 0 (most no-CS modules need 3).
  - Picture turned the wrong way for the nurse: TFT_ROTATION 0-3 in config.h.
  - Buzzer silent: check S8050 pinout (E-B-C, flat face) and BUZZER_ENABLED.
