#pragma once
#include <Arduino.h>

// =================================================================================
// stepper.h — Motor driver, limit switches, homing, position tracking.
// =================================================================================

// Current plunger position in steps (one step = one STEP pulse to DRV8825).
// 0 = retracted limit, totalTravelSteps = extended limit.
extern long currentSteps;
extern long totalTravelSteps;

// Limit switch ISR state — volatile because written in interrupt context.
extern volatile bool          limitExtHit;
extern volatile bool          limitRetHit;
extern volatile unsigned long limitExtHitMs;
extern volatile unsigned long limitRetHitMs;

// Configure pins and attach limit switch interrupts.
void stepperInit();

// Disable DRV8825 via nENBL pin — de-energizes coils to prevent overheating.
// Call after every move.
void stepperOff();

// Pulse STEP once in the given direction. Returns false and de-energizes if
// the limit for this direction is triggered.
bool stepOnce(int direction);   // +1 = extend, -1 = retract

// Move n steps in direction. Stops early on limit. Calls stepperOff() at end.
void moveSteps(long n, int direction);

// Drive until the corresponding limit fires. Used for homing.
void driveToLimit(int direction);

// Move to an absolute step position.
void moveToPosition(long target);

// Current position as % of full travel. 0% = retracted, 100% = extended.
float posPercent();

// Debounced limit-state queries — safe to call from anywhere.
bool limitExtTriggered();
bool limitRetTriggered();
