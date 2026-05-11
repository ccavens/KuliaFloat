#pragma once

// =================================================================================
// config.h —  All tunable constants in one place. Edit here before deployment.
// =================================================================================

// --- Stepper pins (L298N inputs; ENA/ENB jumpered HIGH) --------------------------
const int IN1 = 2;
const int IN2 = 3;
const int IN3 = 4;
const int IN4 = 5;

// Set to -1 if limit switches are not installed
const int LIMIT_RETRACTED = 6;
const int LIMIT_EXTENDED  = 7;

// Inter-step delay. Increase if motor stalls; decrease for faster moves.
// At 1500 µs/half-step, 2000 half-steps ≈ 3 s full travel.
const unsigned int STEP_DELAY_US = 1500;

// Full plunger travel in half-steps. To recalibrate for your lead screw:
//   measure plunger travel (mm) ÷ lead screw pitch (mm/rev)
//   × 200 full-steps/rev × 2 (half-step factor)
//   e.g. 50 mm / 2 mm/rev × 400 = 10 000 half-steps
// If motion direction is reversed: swap IN3↔IN4 wires on L298N, or flip
// the direction signs in moveToExtended/moveToRetracted in stepper.cpp.
const long FULL_TRAVEL_STEPS = 2000;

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
