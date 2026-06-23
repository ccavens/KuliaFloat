#pragma once
#include <Arduino.h>

// =================================================================================
// stepper.h — Motor driver, limit switches, homing, position tracking.
// =================================================================================

// Current plunger position, mirroring the Tic's commanded position (microsteps of
// the configured step mode). Refreshed from tic.getCurrentPosition() after each
// move, not a per-pulse software counter.
// 0 = retracted limit, totalTravelSteps = extended limit.
extern long currentSteps;
extern long totalTravelSteps;

// Limit switch ISR state — volatile because written in interrupt context.
extern volatile bool          limitExtHit;
extern volatile bool          limitRetHit;
extern volatile unsigned long limitExtHitMs;
extern volatile unsigned long limitRetHitMs;

// Configure I2C + the Tic, attach limit switch interrupts, energize the motor.
// Returns false if the Tic does not acknowledge over I2C (absent/miswired/wrong address)
// so setup() can skip homing rather than block on an unresponsive controller.
bool stepperInit();

// De-energize the Tic — drops coil current to prevent overheating. Call after
// every move.
void stepperOff();

// Define the current plunger position as 0 (used by the retract-homing pass in
// setup() to zero the Tic at the retracted limit).
void stepperSetZero();

// Move n steps in direction. Stops early on limit. Calls stepperOff() at end.
void moveSteps(long n, int direction);

// Drive until the corresponding limit fires. Used for homing. Returns true if a limit
// switch actually triggered; false if it bailed on the step cap / I2C timeout (in which
// case the stop position is meaningless — callers must not zero or measure against it).
bool driveToLimit(int direction);

// Move to an absolute step position.
void moveToPosition(long target);

// Current position as % of full travel. 0% = retracted, 100% = extended.
float posPercent();

// Debounced limit-state queries — safe to call from anywhere.
bool limitExtTriggered();
bool limitRetTriggered();
