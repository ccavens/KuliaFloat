#include <Arduino.h>
#include <ArduinoJson.h>
#include "config.h"
#include "mission.h"
#include "stepper.h"
#include "comms.h"
#include "logger.h"

// =================================================================================
// mission.cpp — Competition and Test mode state machines.
//
// Both modes share a single proportional depth controller (applyDepthControl).
// The controller runs once per 1 Hz tick, applying a step correction proportional
// to the depth error and clamped to DEPTH_CTRL_MAX_STEPS.
//
// Competition state flow (per profile):
//   DESCENDING → HOLD_BOTTOM (30 s continuous) → ASCENDING → HOLD_SURFACE (30 s)
// After both profiles: COMPLETE. Surface breach at any point → FAULT.
//
// Test state flow:
//   DESCENDING → HOLDING (user duration) → ASCENDING → COMPLETE
// =================================================================================

// --- Module state ----------------------------------------------------------------

static MissionMode mode      = MissionMode::NONE;
static CompState   compState = CompState::IDLE;
static TestState   testState = TestState::IDLE;

static int  profileNum    = 0;     // 1 or 2 during competition
static bool breachArmed   = false; // surface-breach check arms only after the float
                                   // first descends past BREACH_ARM_DEPTH_M

// Sensor plausibility tracking (mid-mission failure detection)
static float lastGoodDepth   = 0.0f;
static bool  haveLastGood    = false;
static int   consecutiveBad  = 0;

// Hold timer — tracks continuous in-range time for the active hold phase
static bool          holdInRange  = false;
static unsigned long holdEnterMs  = 0;   // millis() when float last entered valid range

// Competition hold results [profile 0..1][hold 0..1]  (profile 1 = index 0)
static HoldResult holdResults[2][2] = {};

// Test mode
static float         testTargetM    = 0.0f;
static int           testHoldS      = 0;
static unsigned long testHoldStartMs = 0;

// Fault
static bool        faultActive = false;
static const char* faultReason = "";

// --- Helpers ---------------------------------------------------------------------

// error > 0: too shallow, need to sink → retract (dir = -1)
// error < 0: too deep,   need to rise  → extend  (dir = +1)
static void applyDepthControl(float error) {
    if (fabsf(error) < DEPTH_CTRL_DEADBAND_M) return;
    int steps = (int)fminf(fabsf(error) * DEPTH_CTRL_GAIN, (float)DEPTH_CTRL_MAX_STEPS);
    if (steps < 1) return;
    int dir = (error > 0) ? -1 : +1;
    moveSteps(steps, dir);
}

static void resetHoldTimer() {
    holdInRange = false;
    holdEnterMs = 0;
}

// Called every tick while in a hold state. Updates timer, applies correction.
// Returns elapsed seconds if continuously in range, else 0.
static float tickHoldTimer(float effectiveDepth, float minM, float maxM, float targetM) {
    bool inRange = (effectiveDepth >= minM && effectiveDepth <= maxM);

    if (inRange && !holdInRange) {
        holdEnterMs = millis();  // just entered valid range
        holdInRange = true;
    } else if (!inRange) {
        holdInRange = false;     // left range — timer resets on next entry
    }

    applyDepthControl(targetM - effectiveDepth);
    return holdInRange ? (millis() - holdEnterMs) / 1000.0f : 0.0f;
}

// --- Packet senders called from within missionUpdate ----------------------------

static void sendCompPacket(const SensorReading& r, float elapsedS) {
    StaticJsonDocument<256> doc;
    doc["type"]           = "comp_packet";
    doc["t_ms"]           = millis();
    doc["profile"]        = profileNum;
    doc["state"]          = compStateStr();
    doc["depth_m"]        = r.depth_m;
    doc["hold_elapsed_s"] = elapsedS;
    doc["in_range"]       = holdInRange;
    char buf[256];
    serializeJson(doc, buf);
    sendLine(buf);
}

static void sendCompStatus() {
    StaticJsonDocument<320> doc;
    doc["type"]    = "comp_status";
    doc["profile"] = profileNum;
    doc["state"]   = compStateStr();

    auto encodeResult = [](JsonDocument& d, const char* key, int p, int h) {
        if (!holdResults[p][h].attempted) d[key] = nullptr;
        else d[key] = holdResults[p][h].passed ? "PASS" : "FAIL";
    };
    encodeResult(doc, "hold_p1_bottom",  0, 0);
    encodeResult(doc, "hold_p1_surface", 0, 1);
    encodeResult(doc, "hold_p2_bottom",  1, 0);
    encodeResult(doc, "hold_p2_surface", 1, 1);

    char buf[320];
    serializeJson(doc, buf);
    sendLine(buf);
}

static void sendFaultPacket(const SensorReading& r) {
    StaticJsonDocument<192> doc;
    doc["type"]    = "fault";
    doc["reason"]  = faultReason;
    doc["t_ms"]    = millis();
    doc["depth_m"] = r.depth_m;
    char buf[192];
    serializeJson(doc, buf);
    sendLine(buf);
}

// Push the current test-mode state to the topside. Test mode (unlike competition) has no
// per-transition packet otherwise, so the topside Test tab would never see HOLDING/
// ASCENDING/COMPLETE. Sent on every testState change.
static void sendTestStatus() {
    StaticJsonDocument<192> doc;
    doc["type"]     = "test_status";
    doc["state"]    = testStateStr();
    doc["target_m"] = testTargetM;
    doc["hold_s"]   = testHoldS;
    char buf[192];
    serializeJson(doc, buf);
    sendLine(buf);
}

// --- Competition state machine ---------------------------------------------------

static void transitionComp(CompState next) {
    compState = next;
    resetHoldTimer();
    sendCompStatus();
}

static void updateCompetition(const SensorReading& r) {
    float bottomDepth  = r.depth_m + SENSOR_OFFSET_BOTTOM_M;
    float surfaceDepth = r.depth_m - SENSOR_OFFSET_TOP_M;
    float elapsedS     = 0.0f;

    switch (compState) {

        case CompState::DESCENDING: {
            float error = COMP_BOTTOM_TARGET_M - bottomDepth;
            if (fabsf(error) <= DEPTH_ARRIVAL_THRESHOLD_M) {
                holdResults[profileNum - 1][0].attempted = true;
                transitionComp(CompState::HOLD_BOTTOM);
            } else {
                applyDepthControl(error);
            }
            break;
        }

        case CompState::HOLD_BOTTOM: {
            elapsedS = tickHoldTimer(bottomDepth,
                                     COMP_BOTTOM_MIN_M, COMP_BOTTOM_MAX_M,
                                     COMP_BOTTOM_TARGET_M);
            if (elapsedS >= (float)COMP_HOLD_DURATION_S) {
                holdResults[profileNum - 1][0].passed = true;
                holdResults[profileNum - 1][1].attempted = true;
                transitionComp(CompState::ASCENDING);
            }
            break;
        }

        case CompState::ASCENDING: {
            float error = COMP_SURFACE_TARGET_M - surfaceDepth;
            if (fabsf(error) <= DEPTH_ARRIVAL_THRESHOLD_M) {
                transitionComp(CompState::HOLD_SURFACE);
            } else {
                applyDepthControl(error);
            }
            break;
        }

        case CompState::HOLD_SURFACE: {
            elapsedS = tickHoldTimer(surfaceDepth,
                                     COMP_SURFACE_MIN_M, COMP_SURFACE_MAX_M,
                                     COMP_SURFACE_TARGET_M);
            if (elapsedS >= (float)COMP_HOLD_DURATION_S) {
                holdResults[profileNum - 1][1].passed = true;

                if (profileNum < COMP_NUM_PROFILES) {
                    profileNum++;
                    transitionComp(CompState::DESCENDING);
                } else {
                    transitionComp(CompState::COMPLETE);
                    mode = MissionMode::NONE;
                    driveToLimit(+1);  // full extend → positively buoyant → surface
                    sendStatus("competition complete");
                }
            }
            break;
        }

        default:
            break;
    }

    sendCompPacket(r, elapsedS);
}

// --- Test state machine ----------------------------------------------------------

static void updateTest(const SensorReading& r) {
    switch (testState) {

        case TestState::DESCENDING: {
            float error = testTargetM - r.depth_m;
            if (fabsf(error) <= DEPTH_ARRIVAL_THRESHOLD_M) {
                testState    = TestState::HOLDING;
                testHoldStartMs = millis();
                sendTestStatus();
            } else {
                applyDepthControl(error);
            }
            break;
        }

        case TestState::HOLDING: {
            applyDepthControl(testTargetM - r.depth_m);  // hold depth like competition mode
            float elapsed = (millis() - testHoldStartMs) / 1000.0f;
            if (elapsed >= (float)testHoldS) {
                testState = TestState::ASCENDING;
                sendTestStatus();
            }
            break;
        }

        case TestState::ASCENDING: {
            float error = TEST_SURFACE_TARGET_M - r.depth_m;
            if (fabsf(error) <= DEPTH_ARRIVAL_THRESHOLD_M) {
                testState = TestState::COMPLETE;
                sendTestStatus();  // report COMPLETE before the long blocking surface move
                mode      = MissionMode::NONE;
                driveToLimit(+1);  // full extend → surface for the log dump
                sendStatus("test complete");
            } else {
                applyDepthControl(error);
            }
            break;
        }

        default:
            break;
    }
}

// =================================================================================
// PUBLIC INTERFACE
// =================================================================================

void startCompetition() {
    // Clear all prior state
    memset(holdResults, 0, sizeof(holdResults));
    faultActive    = false;
    faultReason    = "";
    breachArmed    = false;   // arms once the float descends past BREACH_ARM_DEPTH_M
    haveLastGood   = false;
    consecutiveBad = 0;
    logClear();               // fresh sample buffer for this run

    mode       = MissionMode::COMPETITION;
    profileNum = 1;
    transitionComp(CompState::DESCENDING);
}

void startTest(float targetDepthM, int holdDurationS) {
    faultActive    = false;
    faultReason    = "";
    breachArmed    = false;          // arms once past BREACH_ARM_DEPTH_M
    haveLastGood   = false;
    consecutiveBad = 0;
    compState      = CompState::IDLE; // reset so surface-breach guard isn't skipped after a competition fault
    logClear();

    testTargetM  = targetDepthM;
    testHoldS    = holdDurationS;
    mode         = MissionMode::TEST;
    testState    = TestState::DESCENDING;
    sendTestStatus();
}

void missionAbort() {
    mode      = MissionMode::NONE;
    compState = CompState::IDLE;
    testState = TestState::IDLE;
    breachArmed = false;
    resetHoldTimer();
    sendTestStatus();  // reflect the reset on the topside Test tab (no-op visual if comp)
    driveToLimit(+1);  // surface on abort so the float isn't left submerged (calls stepperOff)
}

// Common terminal-fault path: report, halt the mission, and surface. Shared by the
// surface-breach and sensor-failure checks. driveToLimit(+1) drives to maximum
// buoyancy (and calls stepperOff) so the float comes up rather than sitting
// submerged where WiFi can't reach for the log dump.
static void triggerFault(const SensorReading& r, const char* reason) {
    faultActive = true;
    faultReason = reason;
    sendFaultPacket(r);   // best-effort; dropped while submerged, seen after surfacing
    if (mode == MissionMode::COMPETITION) {
        transitionComp(CompState::FAULT);
    } else {
        testState = TestState::IDLE;
        sendTestStatus();   // surface the fault on the Test tab (no TestState::FAULT exists)
    }
    mode = MissionMode::NONE;
    driveToLimit(+1);
}

void missionUpdate(const SensorReading& r) {
    if (mode == MissionMode::NONE) return;

    // Sensor offline at boot — readSensor() returns zeros which would look like a
    // breach. Bail; the motor holds its last position until a valid reading.
    if (!sensorOk) return;

    // --- Sensor plausibility (mid-mission failure detection) ---
    // The MS5837 library does not flag a runtime I2C failure, so a dead sensor keeps
    // returning frozen/garbage values. Reject implausible readings; after several in
    // a row, declare SENSOR_FAULT and surface rather than "correcting" on bad data.
    bool implausible =
        (r.depth_m < SENSOR_MIN_DEPTH_M) ||
        (r.depth_m > SENSOR_MAX_DEPTH_M) ||
        (haveLastGood && fabsf(r.depth_m - lastGoodDepth) > SENSOR_MAX_DELTA_M);

    if (implausible) {
        if (++consecutiveBad >= SENSOR_FAULT_TICKS) triggerFault(r, "SENSOR_FAULT");
        return;  // never act on an implausible reading
    }
    consecutiveBad = 0;
    lastGoodDepth  = r.depth_m;
    haveLastGood   = true;

    // --- Surface-breach check (arms only after the float is genuinely underway) ---
    float checkDepth = r.depth_m + SENSOR_OFFSET_BOTTOM_M;
    if (!breachArmed && checkDepth > BREACH_ARM_DEPTH_M) breachArmed = true;
    if (breachArmed && compState != CompState::FAULT &&
        checkDepth <= SURFACE_BREACH_THRESHOLD_M) {
        triggerFault(r, "SURFACE_BREACH");
        return;
    }

    if (mode == MissionMode::COMPETITION) updateCompetition(r);
    else if (mode == MissionMode::TEST)   updateTest(r);
}

// --- State accessors -------------------------------------------------------------

MissionMode getMissionMode()     { return mode; }
CompState   getCompState()       { return compState; }
TestState   getTestState()       { return testState; }
int         getCurrentProfile()  { return (mode == MissionMode::COMPETITION) ? profileNum : 0; }
float       getHoldElapsedS()    { return holdInRange ? (millis() - holdEnterMs) / 1000.0f : 0.0f; }
bool        isHoldInRange()      { return holdInRange; }
bool        isFaultActive()      { return faultActive; }
const char* getFaultReason()     { return faultReason; }

HoldResult getHoldResult(int profile, int holdIdx) {
    if (profile < 1 || profile > 2 || holdIdx < 0 || holdIdx > 1)
        return {false, false};
    return holdResults[profile - 1][holdIdx];
}

const char* missionModeStr() {
    switch (mode) {
        case MissionMode::COMPETITION: return "COMPETITION";
        case MissionMode::TEST:        return "TEST";
        default:                       return "NONE";
    }
}

const char* compStateStr() {
    switch (compState) {
        case CompState::DESCENDING:    return "DESCENDING";
        case CompState::HOLD_BOTTOM:   return "HOLD_BOTTOM";
        case CompState::ASCENDING:     return "ASCENDING";
        case CompState::HOLD_SURFACE:  return "HOLD_SURFACE";
        case CompState::COMPLETE:      return "COMPLETE";
        case CompState::FAULT:         return "FAULT";
        default:                       return "IDLE";
    }
}

const char* testStateStr() {
    switch (testState) {
        case TestState::DESCENDING: return "DESCENDING";
        case TestState::HOLDING:    return "HOLDING";
        case TestState::ASCENDING:  return "ASCENDING";
        case TestState::COMPLETE:   return "COMPLETE";
        default:                    return "IDLE";
    }
}
