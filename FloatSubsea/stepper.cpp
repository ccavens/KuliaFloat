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

static bool driverEnabled = false;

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
    if (ENABLE_PIN >= 0) digitalWrite(ENABLE_PIN, HIGH);  // nENBL HIGH = disabled
    driverEnabled = false;
}

static void stepperOn() {
    if (!driverEnabled && ENABLE_PIN >= 0) {
        digitalWrite(ENABLE_PIN, LOW);  // nENBL LOW = enabled
        delayMicroseconds(10);          // DRV8825 charge-pump settle before first STEP
        driverEnabled = true;
    }
}

bool stepOnce(int direction) {
    if (direction > 0 && limitExtTriggered()) { stepperOff(); return false; }
    if (direction < 0 && limitRetTriggered()) { stepperOff(); return false; }
    stepperOn();
    digitalWrite(DIR_PIN, direction > 0 ? HIGH : LOW);
    delayMicroseconds(2);  // DIR setup time before STEP pulse
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);  // STEP pulse width — 5 µs gives margin over DRV8825's 1.9 µs minimum
    digitalWrite(STEP_PIN, LOW);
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
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN,  OUTPUT);
    if (ENABLE_PIN >= 0) pinMode(ENABLE_PIN, OUTPUT);
    digitalWrite(STEP_PIN, LOW);
    digitalWrite(DIR_PIN,  LOW);
    stepperOff();

    // Optional software-controlled microstepping. If M_PIN is -1, the pin is
    // hardware-configured (jumper or pull-down) and left alone.
    if (M0_PIN >= 0) { pinMode(M0_PIN, OUTPUT); digitalWrite(M0_PIN, MICROSTEP_M0); }
    if (M1_PIN >= 0) { pinMode(M1_PIN, OUTPUT); digitalWrite(M1_PIN, MICROSTEP_M1); }
    if (M2_PIN >= 0) { pinMode(M2_PIN, OUTPUT); digitalWrite(M2_PIN, MICROSTEP_M2); }

    if (LIMIT_RETRACTED >= 0) {
        pinMode(LIMIT_RETRACTED, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LIMIT_RETRACTED), isrLimitRet, RISING);
    }
    if (LIMIT_EXTENDED >= 0) {
        pinMode(LIMIT_EXTENDED, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LIMIT_EXTENDED), isrLimitExt, RISING);
    }
}
