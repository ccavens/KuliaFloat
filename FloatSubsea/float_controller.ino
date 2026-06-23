// float_controller.ino — Root supervisor
//
// Initialises all modules, runs the main loop, and kicks the hardware watchdog.
// If any module hangs or crashes past WATCHDOG_TIMEOUT_MS, the Mbed OS hardware
// watchdog resets the MCU and the entire system restarts cleanly from setup().
//
// Module isolation — each module has its own init() returning bool:
//   Sensor fails  → depth reads 0, comms and motor still work for manual debug
//   WiFi fails    → motor and sensor still run, output goes to Serial only
//   Motor fault   → limit switches de-energize coils; other modules unaffected
//
// Target: Arduino Portenta H7 (Arduino Mbed OS Portenta Boards core)
// Libraries: ArduinoJson (Benoit Blanchon). MS5837 (Blue Robotics) is vendored
//   into this sketch — see sensor.cpp for why the 1.1.1 release can't be used.

#include <Arduino.h>
#include <mbed.h>        // hardware watchdog (Mbed OS built-in)
#include "config.h"
#include "stepper.h"
#include "sensor.h"
#include "comms.h"
#include "mission.h"
#include "logger.h"

static unsigned long lastSampleMs = 0;

void setup() {
    Serial.begin(115200);
    // No while(!Serial) — float boots headless without a USB host.

    // --- Module init ---
    bool stOk = stepperInit();
    if (!stOk) Serial.println("WARNING: stepper/Tic offline — homing skipped, motor unavailable");

    bool sOk = sensorInit();
    if (!sOk) Serial.println("WARNING: sensor offline — depth control unavailable");

    // --- Depth reference tare ---
    // Zero the depth reference against the real in-air atmospheric pressure so depth isn't
    // biased by the library's fixed 101300 Pa assumption. Guarded: tare ONLY if the float
    // looks like it's in air at boot. The first read uses the default reference; if it
    // shows we're at/near the surface it's safe to tare and re-read. Taring while
    // submerged would fold the water column into the reference (every depth would read ~0).
    SensorReading boot = readSensor();
    if (sOk && boot.depth_m <= BOOT_SURFACE_DEPTH_M) {
        sensorTare();
        boot = readSensor();   // refresh with the tared reference (≈ 0 m in air)
    }

    // --- Homing ---
    if (!stOk) {
        // Tic didn't answer — don't block on moves it can't perform. The MOVE_TIMEOUT_MS
        // escape would bound each move anyway, but skipping homing is cleaner.
        Serial.println("Homing skipped (Tic unavailable). totalTravelSteps = 0");
    } else if (sOk && boot.depth_m > BOOT_SURFACE_DEPTH_M) {
        // If sensor reads submerged at boot (e.g. power cycle in water), driving to
        // the retracted limit first would make the float sink further before recovering.
        // Safe fallback: skip straight to extended so it always tries to surface.
        Serial.println("Homing: submerged at boot — driving to extended only");
        driveToLimit(+1);
        totalTravelSteps = currentSteps;
        Serial.println("WARNING: total travel unknown — recalibrate at surface");
    } else {
        // Surface boot: full two-point home. Each pass MUST actually reach its switch;
        // if driveToLimit() bails on the step cap or an I2C timeout the stop position is
        // meaningless, so we must not zero or measure travel against it.
        Serial.println("Homing: seeking retracted limit...");
        if (!driveToLimit(-1)) {
            // Never reached the retracted switch — a zero set here would be garbage.
            // Fail safe to maximum buoyancy and leave travel uncalibrated.
            Serial.println("WARNING: retract homing failed (no limit hit) — driving to extended, travel unknown; recalibrate at surface");
            driveToLimit(+1);
            totalTravelSteps = currentSteps;
        } else {
            stepperSetZero();   // define the retracted limit as position 0 (zeros the Tic)
            Serial.println("Homing: seeking extended limit...");
            if (!driveToLimit(+1)) {
                // Zeroed correctly, but never reached the far end: travel is unreliable.
                Serial.println("WARNING: extend homing failed (no limit hit) — travel unknown; recalibrate at surface");
                totalTravelSteps = currentSteps;
            } else {
                totalTravelSteps = currentSteps;
                Serial.print("Total travel: ");
                Serial.print(totalTravelSteps);
                Serial.println(" steps");
            }
        }
    }

    bool cOk = commsInit();
    if (!cOk) Serial.println("WARNING: WiFi offline — running headless");

    Serial.println("Ready. Awaiting mission command (start_competition / start_test).");
    lastSampleMs = millis();

    // Start the hardware watchdog only after all blocking init (homing + WiFi) has
    // completed. Starting it earlier risks firing during setup and causing an
    // infinite reset loop before loop() ever runs.
    mbed::Watchdog::get_instance().start(WATCHDOG_TIMEOUT_MS);
}

void loop() {
    // Kick the watchdog at the top of every loop. Any hang past WATCHDOG_TIMEOUT_MS
    // triggers a hardware reset instead of leaving the system in a broken state.
    mbed::Watchdog::get_instance().kick();

    commsLoop();

    unsigned long now = millis();
    if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
        lastSampleMs = now;
        SensorReading r = readSensor();
        sendTelemetry(r);
        // Buffer the sample whenever a mission is active so the depth/pressure
        // profile survives the dive (WiFi is dead underwater) for a later get_log.
        if (getMissionMode() != MissionMode::NONE) logSample(r);
        missionUpdate(r);
    }
}
