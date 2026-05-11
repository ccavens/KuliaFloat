#include <Arduino.h>
#include <ArduinoJson.h>
#include "config.h"
#include "mission.h"
#include "stepper.h"
#include "comms.h"

// =================================================================================
// mission.cpp — Calibration state machine and continuous hover correction.
// =================================================================================

bool calActive    = false;
bool hoverActive  = false;
long neutralSteps = -1;
long homeSteps    = -1;

enum CalState { CAL_IDLE, CAL_SETTLING, CAL_MEASURING };
static CalState      calState              = CAL_IDLE;
static long          lastSurfaceSteps      = 0;
static unsigned long calPhaseStartMs       = 0;
static unsigned long hoverLastCorrectionMs = 0;

// =================================================================================
// CALIBRATION
// =================================================================================
//
// Slowly retracts the plunger in CAL_STEP_INCREMENT increments.
// After each move, waits CAL_SETTLE_MS for the float to reach equilibrium.
// Records the last position where the float was still at the surface,
// then backs off CAL_SURFACE_BACKOFF steps as a reliable surface margin.
//
// Must be re-run each session — weight config changes between deployments.

void startCalibration() {
    hoverActive = false;  // stop hovering — calibration takes full motor control
    // Move to extended first so every calibration starts from a consistent position.
    moveToPosition(totalTravelSteps);
    calActive        = true;
    lastSurfaceSteps = currentSteps;
    calPhaseStartMs  = millis();
    calState         = CAL_SETTLING;
    sendStatus("calibrating - starting scan from extended position");
}

static void updateCalibration(const SensorReading& r) {
    unsigned long now = millis();

    // Collapse settling into measurement in the same tick when ready.
    if (calState == CAL_SETTLING) {
        if (now - calPhaseStartMs < CAL_SETTLE_MS) return;
        calState = CAL_MEASURING;
    }

    if (calState == CAL_MEASURING) {
        if (r.depth_m <= CAL_SURFACE_DEPTH) {
            // Still at surface — record this position and retract another increment
            lastSurfaceSteps = currentSteps;

            {
                StaticJsonDocument<128> doc;
                doc["type"]      = "cal_progress";
                doc["depth_m"]   = r.depth_m;
                doc["pos_steps"] = currentSteps;
                doc["pos_pct"]   = posPercent();
                char buf[128];
                serializeJson(doc, buf);
                sendLine(buf);
            }

            moveSteps(CAL_STEP_INCREMENT, -1);

            if (limitRetTriggered()) {
                // Ran out of travel without finding a sink point
                calActive = false;
                calState  = CAL_IDLE;
                sendStatus("cal error - no sink detected across full travel range");
                return;
            }

            calPhaseStartMs = millis();
            calState        = CAL_SETTLING;

        } else if (r.depth_m >= CAL_SINK_DEPTH) {
            // Sinking detected — lastSurfaceSteps was the neutral point
            neutralSteps = lastSurfaceSteps;
            homeSteps    = neutralSteps + CAL_SURFACE_BACKOFF;
            if (homeSteps > totalTravelSteps) homeSteps = totalTravelSteps;

            moveToPosition(homeSteps);

            calActive             = false;
            calState              = CAL_IDLE;
            hoverActive           = true;
            hoverLastCorrectionMs = millis();

            StaticJsonDocument<192> doc;
            doc["type"]          = "cal_complete";
            doc["neutral_steps"] = neutralSteps;
            doc["home_steps"]    = homeSteps;
            doc["home_pct"]      = posPercent();
            doc["total_steps"]   = totalTravelSteps;
            char buf[192];
            serializeJson(doc, buf);
            sendLine(buf);

        } else {
            // Depth between thresholds — ambiguous, settle more before deciding
            calPhaseStartMs = millis();
            calState        = CAL_SETTLING;
        }
    }
}

// =================================================================================
// HOVER
// =================================================================================
//
// Runs after calibration. On each 1 Hz tick:
//   - Skip if HOVER_COOLDOWN_MS hasn't elapsed (prevents oscillation).
//   - Calculate depth error. Target is the surface (0 m).
//   - Convert to steps via HOVER_GAIN. If result rounds to < 1, skip entirely —
//     the motor cannot do fractional steps and attempting it stresses the driver.
//   - Cap at HOVER_MAX_STEPS so no single correction overshoots.

static void updateHover(const SensorReading& r) {
    if (millis() - hoverLastCorrectionMs < HOVER_COOLDOWN_MS) return;

    float error = r.depth_m;  // target = 0 m (surface); positive = too deep

    int steps = 0;
    int dir   = 0;

    if (error > HOVER_DEADBAND_M) {
        steps = (int)(error * HOVER_GAIN + 0.5f);
        dir   = +1;  // extend — add buoyancy
    } else if (error < -HOVER_DEADBAND_M) {
        steps = (int)(-error * HOVER_GAIN + 0.5f);
        dir   = -1;  // retract — reduce buoyancy
    }

    if (steps < 1) return;   // sub-step correction — ignore, can't do fractional steps
    if (steps > HOVER_MAX_STEPS) steps = HOVER_MAX_STEPS;

    moveSteps(steps, dir);
    hoverLastCorrectionMs = millis();

    StaticJsonDocument<128> doc;
    doc["type"]      = "hover_correction";
    doc["depth_m"]   = r.depth_m;
    doc["steps"]     = steps;
    doc["direction"] = (dir > 0) ? "extend" : "retract";
    char buf[128];
    serializeJson(doc, buf);
    sendLine(buf);
}

// =================================================================================
// PUBLIC INTERFACE
// =================================================================================

void missionUpdate(const SensorReading& r) {
    if (calActive)       updateCalibration(r);
    else if (hoverActive) updateHover(r);
}

void missionAbort() {
    calActive   = false;
    calState    = CAL_IDLE;
    hoverActive = false;
    stepperOff();
}
