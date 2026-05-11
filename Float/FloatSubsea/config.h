#pragma once

// =================================================================================
// config.h — All tunable constants in one place. No code lives here.
// =================================================================================

// L298N stepper driver inputs. ENA/ENB assumed jumpered HIGH (always enabled).
const int IN1 = 2;
const int IN2 = 3;
const int IN3 = 4;
const int IN4 = 5;

// NC limit switches wired to GND + INPUT_PULLUP. Set to -1 if not installed.
//   At rest (NC closed to GND) → LOW  — motor may run
//   Triggered (NC opens)       → HIGH — motor stops immediately
//   Broken wire (open circuit) → HIGH — motor stops (failsafe)
const int LIMIT_RETRACTED = 6;   // top of travel — least volume — negative buoyancy
const int LIMIT_EXTENDED  = 7;   // bottom of travel — most volume — positive buoyancy

// Debounce: limit flag clears only after pin returns LOW AND this many ms elapsed.
const unsigned long DEBOUNCE_MS   = 10;

// Step timing. Increase if motor stalls; decrease for faster moves.
const unsigned int  STEP_DELAY_US = 1500;

// Fluid density for Bar02 depth calculation. 997.0 fresh water, 1029.0 seawater.
const float FLUID_DENSITY = 997.0f;

// WiFi AP credentials
const char     WIFI_SSID[] = "HPA_Float";
const char     WIFI_PASS[] = "matefloat2026";
const uint16_t TCP_PORT    = 8888;

// Sensor read and telemetry send rate
const unsigned long SAMPLE_INTERVAL_MS = 1000UL;

// Hardware watchdog timeout (ms). Must exceed the longest blocking motor move.
// At 1500 µs/step × 2000 steps = 3 s max move — 15 s is a safe margin.
const uint32_t WATCHDOG_TIMEOUT_MS = 15000UL;

// Calibration
const int           CAL_STEP_INCREMENT  = 30;     // half-steps retracted per increment
const unsigned long CAL_SETTLE_MS       = 2000UL; // settle time after each motor move
const float         CAL_SURFACE_DEPTH   = 0.15f;  // m — float considered at surface
const float         CAL_SINK_DEPTH      = 0.30f;  // m — float considered sinking
const int           CAL_SURFACE_BACKOFF = 60;     // extra steps toward extended after neutral found

// Hover
const float         HOVER_DEADBAND_M  = 0.05f;   // m error below which no correction fires
const float         HOVER_GAIN        = 20.0f;   // steps per metre of error
const int           HOVER_MAX_STEPS   = 3;       // max steps applied per correction cycle
const unsigned long HOVER_COOLDOWN_MS = 3000UL;  // min ms between corrections
