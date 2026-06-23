#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoJson.h>
#include "config.h"
#include "comms.h"
#include "stepper.h"
#include "mission.h"
#include "logger.h"

// =================================================================================
// comms.cpp — WiFi AP, TCP server, JSON send/receive, command dispatch.
// =================================================================================

bool wifiOk = false;

static WiFiServer server(TCP_PORT);
static WiFiClient client;
static String     inbuf;

// --- Init ---

bool commsInit() {
    Serial.print("Starting AP: ");
    Serial.println(WIFI_SSID);
    WiFi.beginAP(WIFI_SSID, WIFI_PASS);

    // Timeout after 15 s rather than hanging forever — other modules keep running.
    unsigned long start = millis();
    while (WiFi.status() != WL_AP_LISTENING && WiFi.status() != WL_AP_CONNECTED) {
        if (millis() - start > 15000UL) {
            Serial.println("WiFi AP failed to start — comms offline");
            return false;
        }
        delay(200);
    }
    server.begin();
    wifiOk = true;
    Serial.print("AP IP: ");
    Serial.println(WiFi.localIP());
    return true;
}

// --- Send helpers ---

void sendLine(const char* s) {
    if (!wifiOk || !client || !client.connected()) return;
    client.print(s);
    client.print('\n');
}

void sendStatus(const char* msg) {
    StaticJsonDocument<320> doc;
    doc["type"]        = "status";
    doc["msg"]         = msg;
    doc["pos_steps"]   = currentSteps;
    doc["pos_pct"]     = posPercent();
    doc["total_steps"] = totalTravelSteps;
    doc["mode"]        = missionModeStr();
    doc["comp_state"]  = compStateStr();
    doc["test_state"]  = testStateStr();
    doc["profile"]     = getCurrentProfile();
    doc["fault"]       = isFaultActive();
    char buf[320];
    serializeJson(doc, buf);
    sendLine(buf);
}

void sendTelemetry(const SensorReading& r) {
    StaticJsonDocument<256> doc;
    doc["type"]          = "telemetry";
    doc["company"]       = COMPANY_NUM;
    doc["t_ms"]          = millis();
    doc["depth_m"]       = r.depth_m;
    doc["pressure_mbar"] = r.pressure_mbar;
    doc["temp_c"]        = r.temp_c;
    doc["pos_steps"]     = currentSteps;
    doc["pos_pct"]       = posPercent();
    doc["mode"]          = missionModeStr();
    char buf[256];
    serializeJson(doc, buf);
    sendLine(buf);
}

// --- Command handler ---

static void handleCommand(const String& line) {
    StaticJsonDocument<256> doc;
    if (deserializeJson(doc, line)) { sendStatus("json parse error"); return; }
    const char* cmd = doc["cmd"];
    if (!cmd) { sendStatus("no cmd field"); return; }

    if (strcmp(cmd, "ping") == 0) {
        sendStatus("pong");

    } else if (strcmp(cmd, "status") == 0) {
        sendStatus("ok");

    } else if (strcmp(cmd, "extend") == 0) {
        // Manual motor commands are blocked while a mission owns the actuator — otherwise
        // the operator and the depth controller fight over the plunger every tick.
        if (getMissionMode() != MissionMode::NONE) { sendStatus("busy — abort first"); }
        else { moveToPosition(totalTravelSteps); sendStatus("extended"); }

    } else if (strcmp(cmd, "retract") == 0) {
        if (getMissionMode() != MissionMode::NONE) { sendStatus("busy — abort first"); }
        else { moveToPosition(0); sendStatus("retracted"); }

    } else if (strcmp(cmd, "step") == 0) {
        if (getMissionMode() != MissionMode::NONE) { sendStatus("busy — abort first"); }
        else {
            long n = doc["steps"] | 0L;
            // Same failure mode MAX_TRAVEL_STEPS guards against in driveToLimit: a
            // typo'd count with a failed limit switch would grind the hard stop for
            // minutes (and a full-stroke move already covers the real travel).
            n = constrain(n, -MAX_TRAVEL_STEPS, MAX_TRAVEL_STEPS);
            if      (n > 0) moveSteps( n, +1);
            else if (n < 0) moveSteps(-n, -1);
            sendStatus("stepped");
        }

    } else if (strcmp(cmd, "tare") == 0) {
        // Re-zero the depth reference against in-air atmospheric pressure (dock use).
        // Refuse while a mission is active or if we don't look like we're at the surface —
        // taring underwater would fold the water column into the reference.
        if (getMissionMode() != MissionMode::NONE) {
            sendStatus("busy — abort first");
        } else if (readSensor().depth_m > BOOT_SURFACE_DEPTH_M) {
            sendStatus("tare refused — not at surface");
        } else {
            sensorTare();
            sendStatus("tared");
        }

    } else if (strcmp(cmd, "start_competition") == 0) {
        if (getMissionMode() != MissionMode::NONE) {
            sendStatus("mission already active — abort first");
        } else {
            startCompetition();
            sendStatus("competition started");
        }

    } else if (strcmp(cmd, "start_test") == 0) {
        if (getMissionMode() != MissionMode::NONE) {
            sendStatus("mission already active — abort first");
        } else {
            float depth = doc["target_depth_m"] | TEST_DEFAULT_TARGET_M;
            int   hold  = doc["hold_duration_s"] | TEST_DEFAULT_HOLD_S;
            // Clamp so a typo'd target can't drive the float to the pool floor.
            depth = constrain(depth, TEST_MIN_DEPTH_M, TEST_MAX_DEPTH_M);
            hold  = constrain(hold, 0, TEST_MAX_HOLD_S);
            startTest(depth, hold);
            sendStatus("test started");
        }

    } else if (strcmp(cmd, "abort") == 0) {
        missionAbort();
        sendStatus("aborted");

    } else if (strcmp(cmd, "get_log") == 0) {
        // Dump the buffered mission profile topside (call after surfacing). Blocked during
        // a mission: the dump is a long blocking loop that would freeze depth control.
        if (getMissionMode() != MissionMode::NONE) sendStatus("busy — get_log after surfacing");
        else logDump();

    } else {
        sendStatus("unknown cmd");
    }
}

// --- Loop ---

void commsLoop() {
    if (!wifiOk) return;

    // Always check for a new client. A stale half-open connection can keep
    // client.connected() == true long after the laptop dropped, which would block
    // the reconnect we need for the post-surfacing log dump. Let a new client
    // replace the old one unconditionally.
    WiFiClient candidate = server.accept();  // available() is a deprecated alias of accept() on this core
    if (candidate) {
        if (client && client.connected()) client.stop();
        client = candidate;
        // Cap per-write stalls. Submerging makes the laptop's connection half-open
        // (no FIN/RST through water), and the core's default 1.5 s socket timeout
        // × 2 writes per line stacks ~6-9 s of stall per telemetry tick once the
        // TCP send buffer fills — throttling the 1 Hz control loop and eating most
        // of the 10 s watchdog budget. 100 ms only limits waiting on a full buffer;
        // healthy-link writes are buffered by lwIP without blocking.
        client.setSocketTimeout(100);
        inbuf  = "";
        Serial.println("Client connected");
        sendStatus("connected");
    }

    while (client && client.available()) {
        char c = client.read();
        if (c == '\n') {
            if (inbuf.length() > 0) { handleCommand(inbuf); inbuf = ""; }
        } else {
            if (inbuf.length() < 300) inbuf += c;
        }
    }
}
