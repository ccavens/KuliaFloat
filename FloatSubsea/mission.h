#pragma once
#include <Arduino.h>
#include "sensor.h"

// =================================================================================
// mission.h — Competition and Test mode state machines.
// =================================================================================

enum class MissionMode {
    NONE,         // idle, awaiting command
    COMPETITION,  // two-profile competition run
    TEST          // single-profile test dive
};

enum class CompState {
    IDLE,          // not running
    DESCENDING,    // driving toward bottom target depth
    HOLD_BOTTOM,   // 30 s continuous hold at 2.5 m
    ASCENDING,     // driving toward surface target depth
    HOLD_SURFACE,  // 30 s continuous hold at 0.40 m
    COMPLETE,      // both profiles finished successfully
    FAULT          // surface breach or other critical fault
};

enum class TestState {
    IDLE,
    DESCENDING,
    HOLDING,
    ASCENDING,
    COMPLETE
};

struct HoldResult {
    bool attempted;   // true once this hold phase has started
    bool passed;      // true once 30 s continuous in-range hold completed
};

// --- Lifecycle -------------------------------------------------------------------

// Start a full 2-profile competition run. Float must be at the surface.
void startCompetition();

// Start a single test dive to targetDepthM, hold for holdDurationS seconds, ascend.
void startTest(float targetDepthM, int holdDurationS);

// Emergency stop — de-energizes motor, clears all mission state.
void missionAbort();

// Call once per 1 Hz sensor tick from the main loop.
void missionUpdate(const SensorReading& r);

// --- State accessors (read by comms.cpp) -----------------------------------------

MissionMode getMissionMode();

CompState   getCompState();
TestState   getTestState();

// Current competition profile (1 or 2). 0 if not in competition mode.
int getCurrentProfile();

// Seconds the float has been continuously within the current hold window.
// Returns 0.0 when out of range or not in a hold state.
float getHoldElapsedS();

// True when depth is within the current hold window's valid range.
bool isHoldInRange();

// Pass/fail result for a specific hold.
// profile: 1 or 2.  holdIdx: 0 = bottom hold, 1 = surface hold.
HoldResult getHoldResult(int profile, int holdIdx);

bool        isFaultActive();
const char* getFaultReason();

// String helpers used by comms.cpp for JSON fields
const char* missionModeStr();
const char* compStateStr();
const char* testStateStr();
