#include <Arduino.h>
#include <Wire.h>        // I2C bus shared with the Bar02 depth sensor
#include <Tic.h>         // Pololu Tic T500 stepper controller
#include <mbed.h>        // hardware watchdog — kicked inside the blocking move loops
#include "config.h"
#include "stepper.h"

// =================================================================================
// stepper.cpp — Pololu Tic T500 (I2C) motor driver, limit switches, homing,
// position tracking. The Tic generates step pulses and runs its own motion
// profile; we send high-level position/velocity targets and poll until done.
// =================================================================================

static TicI2C tic(TIC_I2C_ADDRESS);

long currentSteps     = 0;
long totalTravelSteps = 0;

volatile bool          limitExtHit   = false;
volatile bool          limitRetHit   = false;
volatile unsigned long limitExtHitMs = 0;
volatile unsigned long limitRetHitMs = 0;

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
// Called every poll iteration of a move — the opposite limit may have re-closed.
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

// Kick the watchdog so long blocking moves (homing, full-travel surface) can't trip
// the 10 s reset. Must be guarded: boot homing runs before Watchdog::start(), and
// kicking a never-initialised IWDG handle writes through a NULL Instance pointer that
// the core's MPU ROM write-protection turns into a hard fault.
static void kickWatchdog() {
    mbed::Watchdog &wd = mbed::Watchdog::get_instance();
    if (wd.is_running()) wd.kick();
}

void stepperOff() {
    tic.deenergize();   // drop coil current between moves to prevent overheating
}

// Re-enable the Tic before a move. stepperOff() deenergizes between moves, so without
// this a second command would silently fail to move the motor.
static void stepperOn() {
    tic.exitSafeStart();
    tic.energize();
}

void stepperSetZero() {
    tic.haltAndSetPosition(0);
    currentSteps = 0;
}

void moveSteps(long n, int direction) {
    if (n <= 0) { stepperOff(); return; }
    stepperOn();
    long target = tic.getCurrentPosition() + n * direction;
    tic.setTargetPosition(target);

    // Poll until the Tic reaches the target. It is open-loop, so getCurrentPosition()
    // always converges to target even if the motor physically stalls — the limit
    // switch is the physical-end safety. Kick the watchdog and reset the Tic's command
    // timeout every iteration so the move can't trip either.
    while (true) {
        kickWatchdog();
        tic.resetCommandTimeout();
        long pos = tic.getCurrentPosition();
        if (direction > 0 && limitExtTriggered()) { tic.haltAndSetPosition(pos); break; }
        if (direction < 0 && limitRetTriggered()) { tic.haltAndSetPosition(pos); break; }
        updateLimitFlags();
        if (direction > 0 ? (pos >= target) : (pos <= target)) break;
    }
    currentSteps = tic.getCurrentPosition();
    stepperOff();
}

void moveToPosition(long target) {
    long diff = target - tic.getCurrentPosition();
    if      (diff > 0) moveSteps( diff, +1);
    else if (diff < 0) moveSteps(-diff, -1);
    else stepperOff();
}

void driveToLimit(int direction) {
    // Velocity mode: run toward the limit at full speed until the switch fires. Cap
    // travel so a stuck/misaligned switch can't grind the carriage into the hard stop;
    // MAX_TRAVEL_STEPS must exceed the real stroke or homing stops short and
    // mis-measures travel.
    stepperOn();
    tic.setTargetVelocity(direction > 0 ? (int32_t)TIC_MAX_SPEED : -(int32_t)TIC_MAX_SPEED);
    long start    = tic.getCurrentPosition();
    bool hitLimit = false;
    while (true) {
        kickWatchdog();
        tic.resetCommandTimeout();
        long pos = tic.getCurrentPosition();
        if (direction > 0 && limitExtTriggered()) { hitLimit = true; break; }
        if (direction < 0 && limitRetTriggered()) { hitLimit = true; break; }
        updateLimitFlags();
        long traveled = pos - start;
        if (traveled < 0) traveled = -traveled;
        if (traveled >= MAX_TRAVEL_STEPS) break;   // safety cap
    }
    tic.haltAndHold();
    currentSteps = tic.getCurrentPosition();
    stepperOff();
    if (!hitLimit) Serial.println("WARNING: driveToLimit hit step cap before limit switch");
}

float posPercent() {
    if (totalTravelSteps == 0) return 0.0f;
    return (float)currentSteps / (float)totalTravelSteps * 100.0f;
}

// --- Init ---

void stepperInit() {
    Wire.begin();   // harmless that sensorInit() also calls it; stepperInit runs first

    // Configure the Tic at runtime so the firmware is self-contained (no reliance on
    // settings saved via the Pololu GUI). setProduct MUST precede setCurrentLimit so
    // the library converts mA to the correct T500 current code.
    tic.setProduct(TicProduct::T500);
    tic.setStepMode(TIC_STEP_MODE);
    tic.setCurrentLimit(TIC_CURRENT_LIMIT_MA);
    tic.setMaxSpeed(TIC_MAX_SPEED);
    tic.setStartingSpeed(TIC_STARTING_SPEED);
    tic.setMaxAccel(TIC_MAX_ACCEL);
    tic.setMaxDecel(TIC_MAX_DECEL);
    tic.haltAndSetPosition(0);
    currentSteps = 0;
    tic.exitSafeStart();
    tic.energize();   // homing runs immediately after stepperInit() in setup()

    if (LIMIT_RETRACTED >= 0) {
        pinMode(LIMIT_RETRACTED, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LIMIT_RETRACTED), isrLimitRet, RISING);
    }
    if (LIMIT_EXTENDED >= 0) {
        pinMode(LIMIT_EXTENDED, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LIMIT_EXTENDED), isrLimitExt, RISING);
    }
}
