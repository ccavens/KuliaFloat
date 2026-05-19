#pragma once

// =================================================================================
// config.h —  All tunable constants in one place. Edit here before deployment.
// =================================================================================

// --- Stepper pins (DRV8825 driving NEMA 17, 200 steps/rev, 8 mm lead screw) ------
// STEP: pulse HIGH to advance one step. DIR: HIGH = extend, LOW = retract.
// ENABLE (nENBL, active-LOW): HIGH de-energizes coils between moves to prevent heating.
//   Set to -1 if nENBL is not wired (motor stays energized — will overheat in water).
// nSLEEP + nRESET on the DRV8825 must be held HIGH. On most breakout boards these
//   are tied together — connect the pair to 3.3 V or bridge them with a jumper.
const int STEP_PIN   = 2;
const int DIR_PIN    = 3;
const int ENABLE_PIN = 4;

// DRV8825 microstepping mode pins (M0, M1, M2).
// Set to -1 if the pins are hardware-configured via jumpers (leave floating = full step).
// If wired to the Arduino, set the pin numbers and the MICROSTEP_Mx levels below.
//
// NEMA 17 (200 steps/rev) + 8 mm lead screw → steps per mm by mode:
//   Full step  M0=0 M1=0 M2=0 :  200 / 8 =  25 steps/mm   (fastest travel)
//   Half step  M0=1 M1=0 M2=0 :  400 / 8 =  50 steps/mm
//   1/4 step   M0=0 M1=1 M2=0 :  800 / 8 = 100 steps/mm
//   1/8 step   M0=1 M1=1 M2=0 : 1600 / 8 = 200 steps/mm   (smooth, recommended)
//   1/16 step  M0=0 M1=0 M2=1 : 3200 / 8 = 400 steps/mm
//   1/32 step  M0=1 M1=0 M2=1 : 6400 / 8 = 800 steps/mm
//
// NOTE: if you change microstepping mode, rescale DEPTH_CTRL_GAIN by the same factor
// (e.g. switching from full step to 1/8 step → multiply DEPTH_CTRL_GAIN by 8).
const int M0_PIN = -1;
const int M1_PIN = -1;
const int M2_PIN = -1;
const int MICROSTEP_M0 = LOW;   // LOW+LOW+LOW = full step
const int MICROSTEP_M1 = LOW;
const int MICROSTEP_M2 = LOW;

// Set to -1 if limit switches are not installed
const int LIMIT_RETRACTED = 6;
const int LIMIT_EXTENDED  = 7;

// Limit switch debounce (ms): flag clears only after pin returns LOW for this long.
const unsigned int DEBOUNCE_MS = 10;

// Inter-step delay (µs). Increase if the motor stalls; decrease for faster travel.
// NEMA 17 (59 Ncm, 2 A) at 12 V via DRV8825 is reliable down to ~300 µs full-step.
// At full step + 1500 µs: 25 steps/mm × 1500 µs ≈ 15 mm/s syringe travel.
// Total travel time depends on syringe stroke — measure after homing to tune.
const unsigned int STEP_DELAY_US = 1500;

// --- Sensor ----------------------------------------------------------------------
// 997.0 = fresh water; change to 1029.0 for seawater
const float FLUID_DENSITY = 997.0f;

// --- Logging ---------------------------------------------------------------------
const int           MAX_SAMPLES        = 600;      // 10 min @ 1 Hz
const unsigned long SAMPLE_INTERVAL_MS = 1000UL;

// --- WiFi access point -----------------------------------------------------------
const char     WIFI_SSID[] = "HPA_Float";
const char     WIFI_PASS[] = "matefloat2026";
const uint16_t TCP_PORT    = 8888;

// --- Watchdog --------------------------------------------------------------------
// If loop() stalls longer than this (ms), the hardware resets the MCU.
// Must be > longest blocking operation (stepper full travel ≈ 3 s).
const uint32_t WATCHDOG_TIMEOUT_MS = 10000UL;

// =================================================================================
// COMPETITION MODE PARAMETERS — Adjust these before each event
// =================================================================================

// Depth targets (measured from float reference points, after sensor offset correction)
const float COMP_BOTTOM_TARGET_M  = 2.50f;   // descent target from float bottom
const float COMP_SURFACE_TARGET_M = 0.40f;   // ascent target from float top
const int   COMP_HOLD_DURATION_S  = 30;      // required continuous in-range hold time
const int   COMP_NUM_PROFILES     = 2;       // number of identical profiles to execute

// Hold validation windows — timer resets completely if depth leaves these bounds
const float COMP_BOTTOM_MIN_M  = 2.27f;   // lower bound: 2.5 m − 0.23 m
const float COMP_BOTTOM_MAX_M  = 2.83f;   // upper bound: 2.5 m + 0.33 m
const float COMP_SURFACE_MIN_M = 0.07f;   // lower bound: 0.4 m − 0.33 m
const float COMP_SURFACE_MAX_M = 0.73f;   // upper bound: 0.4 m + 0.33 m

// Sensor position offsets (meters).
// SENSOR_OFFSET_BOTTOM_M: added to depth_m to get depth from float bottom.
//   Positive when sensor is above the bottom reference point.
// SENSOR_OFFSET_TOP_M: subtracted from depth_m to get depth from float top.
//   Positive when sensor is below the top reference point.
// Set both to 0 if the sensor is centered and no correction is needed.
const float SENSOR_OFFSET_BOTTOM_M = 0.00f;
const float SENSOR_OFFSET_TOP_M    = 0.00f;

// =================================================================================
// FAULT THRESHOLDS
// =================================================================================

// Once the float has begun descending, depth at or below this value triggers a
// SURFACE_BREACH fault, halts the mission, and logs a fault event.
const float SURFACE_BREACH_THRESHOLD_M = 0.00f;

// Depth above which the float is considered "still at surface" during boot homing.
// Set conservatively — surface chop and sensor noise should stay below this.
const float BOOT_SURFACE_DEPTH_M = 0.15f;

// =================================================================================
// DEPTH PROPORTIONAL CONTROLLER
// =================================================================================
// Used for all descent, ascent, and hold corrections. One correction per 1 Hz tick.
//   error = targetDepth − currentDepth
//   steps = clamp(|error| × DEPTH_CTRL_GAIN, 0, DEPTH_CTRL_MAX_STEPS)
//   direction: error > 0 → retract (sink); error < 0 → extend (rise)

const float DEPTH_CTRL_GAIN         = 60.0f;   // steps per meter of depth error
const int   DEPTH_CTRL_MAX_STEPS    = 250;      // maximum steps per 1 Hz correction
const float DEPTH_CTRL_DEADBAND_M   = 0.05f;   // ±5 cm — no correction within this band
const float DEPTH_ARRIVAL_THRESHOLD_M = 0.12f; // within this band → consider arrived

// =================================================================================
// TEST MODE DEFAULTS
// =================================================================================
// These are defaults only; actual values are sent by the topside start_test command.
const float TEST_DEFAULT_TARGET_M   = 1.00f;   // default descent target in test mode
const int   TEST_DEFAULT_HOLD_S     = 10;      // default hold duration in test mode
const float TEST_SURFACE_TARGET_M   = 0.20f;   // ascent endpoint in test mode
