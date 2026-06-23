#pragma once

#include <Tic.h>   // Pololu Tic stepper controller — for the TicStepMode enum below

// =================================================================================
// config.h —  All tunable constants in one place. Edit here before deployment.
// =================================================================================

// --- Stepper: Pololu Tic T500 over I2C (NEMA 17, 200 steps/rev, 8 mm lead screw) --
// The Tic is a standalone controller commanded over I2C: it generates the step
// pulses and runs its own trapezoidal motion profile, so the firmware sends
// high-level position/velocity targets instead of toggling STEP/DIR. Limit switches
// stay wired to the Portenta (LIMIT_* below) — homing/fail-safe is NOT delegated to
// the Tic. Install Pololu's "Tic" library (tic-arduino) via the Arduino IDE.

// Tic I2C device number → 7-bit address (device 14 = 0x0E). The Tic and the Bar02 depth
// sensor are on SEPARATE hardware I2C peripherals: Tic on SDA PH_8 / SCL PH_7 (see WireTic
// in stepper.cpp); Bar02 at 0x76 on SDA PH_12 / SCL PH_11 (see WireBar in sensor.cpp).
const uint8_t TIC_I2C_ADDRESS = 14;

// Step mode. The T500 supports ONLY full / half / quarter / eighth (no 1/16, 1/32).
// NEMA 17 (200 steps/rev) + 8 mm lead screw → steps per mm by mode:
//   Full step  :  200 / 8 =  25 steps/mm   (fastest travel)
//   1/2 step   :  400 / 8 =  50 steps/mm
//   1/4 step   :  800 / 8 = 100 steps/mm
//   1/8 step   : 1600 / 8 = 200 steps/mm   (smoothest the T500 allows)
//
// NOTE: if you change step mode, rescale DEPTH_CTRL_GAIN by the same factor (e.g.
// full step → 1/8 step → multiply DEPTH_CTRL_GAIN by 8). Cap at 1/8 (T500 limit).
const TicStepMode TIC_STEP_MODE = TicStepMode::Full;

// Software current limit (mA), applied at runtime. The T500 does ~1.5 A/phase max
// with NO airflow; this float is in a SEALED hull and fused at 5 A total — keep it
// conservative. Start ~800–1000 mA (the library rounds DOWN to the nearest T500
// code) and raise only to the minimum that reliably drives the plunger at depth.
const uint16_t TIC_CURRENT_LIMIT_MA = 900;   // → 880 mA effective (nearest T500 code)

// Motion profile. Tic speeds are in microsteps / 10,000 s; accel/decel in
// microsteps / 100 s². At full step 1 microstep = 1 full step, so:
//   speed_units = full_steps_per_s  × 10000
//   accel_units = full_steps_per_s² × 100
// These are starting points — tune during the water test.
const uint32_t TIC_MAX_SPEED      = 6000000;  // 600 full-steps/s ≈ 24 mm/s (8 mm lead)
const uint32_t TIC_STARTING_SPEED = 0;        // ramp from rest (raise to skip low-speed ramp)
const uint32_t TIC_MAX_ACCEL      = 200000;   // 2000 full-steps/s² (~0.3 s to max speed)
const uint32_t TIC_MAX_DECEL      = 200000;

// Limit switches — normally-closed (NC), wired between a GPIO and GND, read with
// INPUT_PULLUP + a RISING-edge interrupt: not at limit (NC closed) = LOW; at limit
// (NC opens) or a broken wire = HIGH (the fail-safe meaning — homing/fault logic
// drives to max buoyancy). Pin map verified empirically 2026-06-23:
//   RETRACTED → header pin 13, H7 PG_10, EXTI line 10.
//   EXTENDED  → header pin 38 ("I2S SDI"), H7 PI_2, EXTI line 2.
//   PJ_9 (header pin 10 "RX3", an old "EXTENDED" label) is NOT connected — do not use.
//   PE_11 was a still older stale label — also not connected.
// Typed PinName (not int): on this core (-DUSE_ARDUINO_PINOUT) a bare int would bind to the
// pin_size_t pinMode/digitalRead/attachInterrupt overloads and resolve PG_10/PI_2 to the
// WRONG physical pins. The stepper.cpp ">= 0" / "< 0" not-installed guards still work
// because mbed NC promotes to int -1. Set to NC if a limit switch is not installed.
const PinName LIMIT_RETRACTED = PG_10;
const PinName LIMIT_EXTENDED  = PI_2;

// Limit switch debounce (ms): flag clears only after pin returns LOW for this long.
const unsigned int DEBOUNCE_MS = 10;

// driveToLimit() safety cap: if a limit switch is mechanically stuck/misaligned
// and never trips, stop after this many steps instead of grinding into the hard
// stop. MUST be comfortably larger than the real full stroke (totalTravelSteps),
// or the homing extend pass stops short and mis-measures travel. Set to ~1.2× the
// measured stroke (full step ≈ 25 steps/mm, so a 100 mm stroke ≈ 2500 steps).
const long MAX_TRAVEL_STEPS = 3000;

// Wall-clock cap on any single blocking move/homing loop, independent of step
// progress. If the Tic stops responding over I2C, getCurrentPosition() freezes and the
// step-count cap above never advances — without a time limit the loop would spin
// forever. This matters most during BOOT HOMING, which runs before the watchdog starts
// (so a hang there is unrecoverable). MUST exceed the longest legitimate move: a full
// travel at TIC_MAX_SPEED (≈ 2500 steps / 600 steps·s⁻¹ ≈ 4 s) plus accel ramp.
const unsigned long MOVE_TIMEOUT_MS = 8000UL;

// --- Sensor ----------------------------------------------------------------------
// 997.0 = fresh water; change to 1029.0 for seawater
const float FLUID_DENSITY = 997.0f;

// --- Logging ---------------------------------------------------------------------
const int           MAX_SAMPLES        = 600;      // 10 min @ 1 Hz
const unsigned long SAMPLE_INTERVAL_MS = 1000UL;

// MATE company (team) number — required field on every logged/transmitted packet
// so the judges can attribute the depth/pressure graph. Alphanumeric, so a string.
const char          COMPANY_NUM[]      = "0228A";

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
// VERIFY against final 2026 RANGER manual — preview spec says 0.30 m target
const float COMP_SURFACE_TARGET_M = 0.40f;   // ascent target from float top
const int   COMP_HOLD_DURATION_S  = 30;      // required continuous in-range hold time
const int   COMP_NUM_PROFILES     = 2;       // number of identical profiles to execute

// Hold validation windows — timer resets completely if depth leaves these bounds
const float COMP_BOTTOM_MIN_M  = 2.27f;   // lower bound: 2.5 m − 0.23 m
const float COMP_BOTTOM_MAX_M  = 2.83f;   // upper bound: 2.5 m + 0.33 m
// VERIFY against final 2026 RANGER manual — preview spec says 0.30 m target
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
// SURFACE_BREACH fault, halts the mission, and logs a fault event. Set slightly negative
// (below 0 = the tared waterline, and below the COMP_SURFACE_MIN_M hold floor) so a few
// cm of depth noise during the surface hold can't trip a spurious breach; depth only
// reads this negative if the sensor has actually lifted clear of the water. Accurate
// behaviour depends on the in-air pressure tare done at boot (see sensorTare()).
const float SURFACE_BREACH_THRESHOLD_M = -0.05f;

// The surface-breach check stays DISARMED until the float first descends past this
// depth. Without it, a mission started at the surface (depth ≈ 0.00 ± noise) trips
// the breach fault on the very first tick. Must sit above the 0.40 m hold targets
// so it doesn't disarm mid-mission, and above surface-noise amplitude.
const float BREACH_ARM_DEPTH_M = 0.50f;

// Depth above which the float is considered "still at surface" during boot homing.
// Set conservatively — surface chop and sensor noise should stay below this.
const float BOOT_SURFACE_DEPTH_M = 0.15f;

// --- Sensor plausibility (mid-mission failure detection) -------------------------
// The MS5837 library does not flag a runtime I2C failure, so a dead sensor returns
// frozen or garbage values. Reject readings outside [MIN, MAX] m or that jump more
// than MAX_DELTA m between 1 Hz ticks; after FAULT_TICKS consecutive bad readings,
// declare SENSOR_FAULT, surface, and halt. (Range+delta catches spikes/garbage but
// not a perfectly frozen value — see SID notes.)
const float SENSOR_MIN_DEPTH_M  = -0.5f;
const float SENSOR_MAX_DEPTH_M  = 6.0f;
const float SENSOR_MAX_DELTA_M  = 1.0f;   // max plausible depth change per 1 Hz tick
const int   SENSOR_FAULT_TICKS  = 5;      // consecutive bad readings before fault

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

// Safety clamps applied to start_test parameters — a typo'd target (e.g. 40 m)
// would otherwise drive the float to the pool floor and hold it there.
const float TEST_MIN_DEPTH_M        = 0.30f;
const float TEST_MAX_DEPTH_M        = 4.00f;
const int   TEST_MAX_HOLD_S         = 300;
