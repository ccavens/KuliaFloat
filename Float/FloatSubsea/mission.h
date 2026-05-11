#pragma once
#include <Arduino.h>
#include "sensor.h"

// =================================================================================
// mission.h — Calibration state machine and continuous hover correction.
// =================================================================================

extern bool calActive;    // true while calibration scan is running
extern bool hoverActive;  // true after calibration completes
extern long neutralSteps; // last step pos at which float was still at surface (-1 = unknown)
extern long homeSteps;    // neutralSteps + backoff — session surface-hold position (-1 = unknown)

// Begin calibration scan. Moves to extended first, then slowly retracts.
// Only call when float is in water at the surface.
void startCalibration();

// Call once per 1 Hz sensor tick. Drives calibration or hover depending on state.
void missionUpdate(const SensorReading& r);

// Stop calibration or hover immediately and de-energize motor.
void missionAbort();
