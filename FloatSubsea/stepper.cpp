#include <Arduino.h>
#include "config.h"
#include "stepper.h"

// =================================================================================
// stepper.cpp — Motor driver, limit switches, homing, position tracking.
// =================================================================================

long currentSteps     = 0;
long totalTravelSteps = 0;

volatile bool          limitExtHit   = false;
volatile bool          limitRetHit   = false;
volatile unsigned long limitExtHitMs = 0;
volatile unsigned long limitRetHitMs = 0;

static int halfStepIndex = 0;

// Half-step sequence (8 phases). If direction is reversed, swap IN3/IN4 wires on L298N.
static const int HALF_STEP[8][4] = {
    {1, 0, 0, 0},
    {1, 0, 1, 0},
    {0, 0, 1, 0},
    {0, 1, 1, 0},
    {0, 1, 0, 0},
    {0, 1, 0, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1}
};

// --- ISRs --- (fire on RISING edge: NC switch opened or wire broken)
void isrLimitExt() {
    if (!limitExtHit) { limitExtHit = true; limitExtHitMs = millis(); }
}
void isrLimitRet() {
    if (!limitRetHit) { limitRetHit = true; limitRetHitMs = millis(); }
}

// --- Limit queries ---

bool limitExtTriggered() {
    if (LIMIT_EXTENDED < 0) return false;
    if (limitExtHit) return true;
    if (digitalRead(LIMIT_EXTENDED) == HIGH) {
        limitExtHit = true; limitExtHitMs = millis(); return true;
    }
    return false;
}

bool limitRetTriggered() {
    if (LIMIT_RETRACTED < 0) return false;
    if (limitRetHit) return true;
    if (digitalRead(LIMIT_RETRACTED) == HIGH) {
        limitRetHit = true; limitRetHitMs = millis(); return true;
    }
    return false;
}

// Clears a limit flag only after pin returns LOW AND DEBOUNCE_MS has elapsed.
// Called after every successful step — the opposite limit may have re-closed.
static void updateLimitFlags() {
    unsigned long now = millis();
    if (limitExtHit && LIMIT_EXTENDED >= 0 &&
        digitalRead(LIMIT_EXTENDED) == LOW && now - limitExtHitMs >= DEBOUNCE_MS) {
        limitExtHit = false; limitExtHitMs = 0;
    }
    if (limitRetHit && LIMIT_RETRACTED >= 0 &&
        digitalRead(LIMIT_RETRACTED) == LOW && now - limitRetHitMs >= DEBOUNCE_MS) {
        limitRetHit = false; limitRetHitMs = 0;
    }
}

// --- Motor output ---

void stepperOff() {
    digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

static void writeStepPins() {
    digitalWrite(IN1, HALF_STEP[halfStepIndex][0]);
    digitalWrite(IN2, HALF_STEP[halfStepIndex][1]);
    digitalWrite(IN3, HALF_STEP[halfStepIndex][2]);
    digitalWrite(IN4, HALF_STEP[halfStepIndex][3]);
}

bool stepOnce(int direction) {
    if (direction > 0 && limitExtTriggered()) { stepperOff(); return false; }
    if (direction < 0 && limitRetTriggered()) { stepperOff(); return false; }
    halfStepIndex = (halfStepIndex + (direction > 0 ? 1 : 7)) % 8;
    writeStepPins();
    delayMicroseconds(STEP_DELAY_US);
    currentSteps += direction;
    updateLimitFlags();
    return true;
}

void moveSteps(long n, int direction) {
    for (long i = 0; i < n; i++) if (!stepOnce(direction)) break;
    stepperOff();
}

void driveToLimit(int direction) {
    while (stepOnce(direction)) {}
    stepperOff();
}

void moveToPosition(long target) {
    long diff = target - currentSteps;
    if      (diff > 0) moveSteps( diff, +1);
    else if (diff < 0) moveSteps(-diff, -1);
    else stepperOff();
}

float posPercent() {
    if (totalTravelSteps == 0) return 0.0f;
    return (float)currentSteps / (float)totalTravelSteps * 100.0f;
}

// --- Init ---

void stepperInit() {
    pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
    stepperOff();

    if (LIMIT_RETRACTED >= 0) {
        pinMode(LIMIT_RETRACTED, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LIMIT_RETRACTED), isrLimitRet, RISING);
    }
    if (LIMIT_EXTENDED >= 0) {
        pinMode(LIMIT_EXTENDED, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LIMIT_EXTENDED), isrLimitExt, RISING);
    }
}
