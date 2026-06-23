#include <Arduino.h>
#include <Wire.h>        // arduino::MbedI2C — Tic has its own bus (WireTic), separate from Bar02
#include <Tic.h>         // Pololu Tic T500 stepper controller
#include <mbed.h>        // hardware watchdog — kicked inside the blocking move loops
#include "config.h"
#include "stepper.h"

// =================================================================================
// stepper.cpp — Pololu Tic T500 (I2C) motor driver, limit switches, homing,
// position tracking. The Tic generates step pulses and runs its own motion
// profile; we send high-level position/velocity targets and poll until done.
// =================================================================================

// Tic on its own I2C bus (I2C0): SDA PH_8 (header pin 27), SCL PH_7 (header pin 28).
// Declared before `tic` so the pointer passed below is valid; the Bar02 depth sensor uses
// a separate bus (WireBar) in sensor.cpp.
arduino::MbedI2C WireTic(PH_8, PH_7);   // SDA, SCL
static TicI2C tic(TIC_I2C_ADDRESS, &WireTic);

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
// Note: the clear here is a non-atomic read-modify-write against the ISR's set. A trigger
// landing in the tiny window between the LOW check and the clear could be lost, but it
// self-heals: limit*Triggered() re-reads the pin and re-sets the flag while the switch is
// still open. Safe on this single-core MCU; flagged so nobody "optimises" the re-read away.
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
    // timeout every iteration so the move can't trip either. The wall-clock timeout is a
    // last resort: if the Tic stops answering over I2C, getCurrentPosition() freezes and
    // neither pos>=target nor a limit can ever fire, so the loop would otherwise spin
    // forever (fatal during pre-watchdog boot homing).
    unsigned long startMs = millis();
    while (true) {
        kickWatchdog();
        tic.resetCommandTimeout();
        long pos = tic.getCurrentPosition();
        if (direction > 0 && limitExtTriggered()) { tic.haltAndSetPosition(pos); break; }
        if (direction < 0 && limitRetTriggered()) { tic.haltAndSetPosition(pos); break; }
        updateLimitFlags();
        if (direction > 0 ? (pos >= target) : (pos <= target)) break;
        if (millis() - startMs > MOVE_TIMEOUT_MS) {
            tic.haltAndSetPosition(pos);
            Serial.println("WARNING: moveSteps timed out — Tic unresponsive?");
            break;
        }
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

bool driveToLimit(int direction) {
    // Velocity mode: run toward the limit at full speed until the switch fires. Cap
    // travel so a stuck/misaligned switch can't grind the carriage into the hard stop;
    // MAX_TRAVEL_STEPS must exceed the real stroke or homing stops short and
    // mis-measures travel.
    stepperOn();
    tic.setTargetVelocity(direction > 0 ? (int32_t)TIC_MAX_SPEED : -(int32_t)TIC_MAX_SPEED);
    long start    = tic.getCurrentPosition();
    bool hitLimit = false;
    unsigned long startMs = millis();
    // The MAX_TRAVEL_STEPS cap below assumes the position counter advances; if the Tic
    // goes silent over I2C, getCurrentPosition() freezes at `start`, the step cap never
    // trips, and (since the carriage isn't moving) no limit fires either. The wall-clock
    // timeout guarantees an exit — essential here because homing runs before the watchdog.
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
        if (millis() - startMs > MOVE_TIMEOUT_MS) break;   // Tic-unresponsive escape
    }
    tic.haltAndHold();
    currentSteps = tic.getCurrentPosition();
    stepperOff();
    if (!hitLimit) Serial.println("WARNING: driveToLimit stopped (step cap / timeout) before limit switch");
    return hitLimit;
}

float posPercent() {
    if (totalTravelSteps == 0) return 0.0f;
    return (float)currentSteps / (float)totalTravelSteps * 100.0f;
}

// --- Init ---

bool stepperInit() {
    WireTic.begin();   // Tic's own I2C bus; sensorInit() begins its separate bus (WireBar)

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

    // Probe the Tic before energizing/homing. A read-back is the only reliable check —
    // the setX writes above don't report a missing/miswired controller, and homing would
    // otherwise spin on a frozen position counter (the MOVE_TIMEOUT_MS escape now bounds
    // that, but skipping homing entirely on a dead Tic is cleaner and matches the
    // "module fails → others keep running" design in float_controller.ino).
    tic.getOperationState();
    bool ticOk = (tic.getLastError() == 0);
    if (!ticOk) Serial.println("WARNING: Tic not responding over I2C — motor unavailable");

    tic.exitSafeStart();
    tic.energize();   // homing runs immediately after stepperInit() in setup() when ticOk

    if (LIMIT_RETRACTED >= 0) {
        pinMode(LIMIT_RETRACTED, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LIMIT_RETRACTED), isrLimitRet, RISING);
    }
    if (LIMIT_EXTENDED >= 0) {
        pinMode(LIMIT_EXTENDED, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(LIMIT_EXTENDED), isrLimitExt, RISING);
    }
    return ticOk;
}
