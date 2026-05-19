#include <Arduino.h>
#include <ArduinoJson.h>
#include "config.h"
#include "mission.h"
#include "stepper.h"
#include "comms.h"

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
static bool descentBegun  = false; // guards surface-breach check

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
                    stepperOff();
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
            } else {
                applyDepthControl(error);
            }
            break;
        }

        case TestState::HOLDING: {
            float elapsed = (millis() - testHoldStartMs) / 1000.0f;
            if (elapsed >= (float)testHoldS) {
                testState = TestState::ASCENDING;
            }
            break;
        }

        case TestState::ASCENDING: {
            float error = TEST_SURFACE_TARGET_M - r.depth_m;
            if (fabsf(error) <= DEPTH_ARRIVAL_THRESHOLD_M) {
                testState = TestState::COMPLETE;
                mode      = MissionMode::NONE;
                stepperOff();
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
    faultActive  = false;
    faultReason  = "";
    descentBegun = false;

    mode       = MissionMode::COMPETITION;
    profileNum = 1;
    transitionComp(CompState::DESCENDING);
    descentBegun = true;
}

void startTest(float targetDepthM, int holdDurationS) {
    faultActive  = false;
    faultReason  = "";
    descentBegun = false;
    compState    = CompState::IDLE;  // reset so surface-breach guard isn't skipped after a competition fault

    testTargetM  = targetDepthM;
    testHoldS    = holdDurationS;
    mode         = MissionMode::TEST;
    testState    = TestState::DESCENDING;
    descentBegun = true;
}

void missionAbort() {
    mode      = MissionMode::NONE;
    compState = CompState::IDLE;
    testState = TestState::IDLE;
    descentBegun = false;
    resetHoldTimer();
    stepperOff();
}

void missionUpdate(const SensorReading& r) {
    if (mode == MissionMode::NONE) return;

    // If the sensor is offline, readSensor() returns depth=0 which would
    // immediately trigger a false SURFACE_BREACH. Bail out — the motor holds
    // its last position until the next valid reading.
    if (!sensorOk) return;

    // Surface breach check — only after descent has begun
    if (descentBegun && compState != CompState::FAULT) {
        float checkDepth = r.depth_m + SENSOR_OFFSET_BOTTOM_M;
        if (checkDepth <= SURFACE_BREACH_THRESHOLD_M) {
            faultActive = true;
            faultReason = "SURFACE_BREACH";
            stepperOff();
            sendFaultPacket(r);
            if (mode == MissionMode::COMPETITION) {
                transitionComp(CompState::FAULT);
            } else {
                testState = TestState::IDLE;
            }
            mode = MissionMode::NONE;
            return;
        }
    }

    if (mode == MissionMode::COMPETITION) updateCompetition(r);
    else if (mode == MissionMode::TEST)   updateTest(r);
}

// --- State accessors -------------------------------------------------------------

MissionMode getMissionMode()     { return mode; }
CompState   getCompState()       { return compState; }
TestState   getTestState()       { return testState; }
int         getCurrentProfile()  { return profileNum; }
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
