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
    stepperInit();

    bool sOk = sensorInit();
    if (!sOk) Serial.println("WARNING: sensor offline — depth control unavailable");

    // --- Homing ---
    // If sensor reads submerged at boot (e.g. power cycle in water), driving to
    // the retracted limit first would make the float sink further before recovering.
    // Safe fallback: skip straight to extended so it always tries to surface.
    SensorReading boot = readSensor();
    if (sOk && boot.depth_m > BOOT_SURFACE_DEPTH_M) {
        Serial.println("Homing: submerged at boot — driving to extended only");
        driveToLimit(+1);
        totalTravelSteps = currentSteps;
        Serial.println("WARNING: total travel unknown — recalibrate at surface");
    } else {
        Serial.println("Homing: seeking retracted limit...");
        driveToLimit(-1);
        stepperSetZero();   // define the retracted limit as position 0 (zeros the Tic)
        Serial.println("Homing: seeking extended limit...");
        driveToLimit(+1);
        totalTravelSteps = currentSteps;
        Serial.print("Total travel: ");
        Serial.print(totalTravelSteps);
        Serial.println(" steps");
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
