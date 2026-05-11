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

// --- Profile mission parameters --------------------------------------------------
const float          BOTTOM_DEPTH_TARGET = 2.0f;    // m — DESCEND → AT_BOTTOM
const float          SURFACE_DEPTH       = 0.15f;   // m — ASCEND  → AT_SURFACE
const unsigned long  BOTTOM_DWELL_MS     = 5000UL;  // ms to hold at bottom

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
