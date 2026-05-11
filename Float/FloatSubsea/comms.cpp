#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoJson.h>
#include "config.h"
#include "comms.h"
#include "stepper.h"
#include "mission.h"   // for startCalibration, missionAbort, calActive, hoverActive, etc.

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
    doc["type"]          = "status";
    doc["msg"]           = msg;
    doc["pos_steps"]     = currentSteps;
    doc["pos_pct"]       = posPercent();
    doc["total_steps"]   = totalTravelSteps;
    doc["cal_active"]    = calActive;
    doc["hover_active"]  = hoverActive;
    doc["neutral_steps"] = neutralSteps;
    doc["home_steps"]    = homeSteps;
    char buf[320];
    serializeJson(doc, buf);
    sendLine(buf);
}

void sendTelemetry(const SensorReading& r) {
    StaticJsonDocument<256> doc;
    doc["type"]          = "telemetry";
    doc["t_ms"]          = millis();
    doc["depth_m"]       = r.depth_m;
    doc["pressure_mbar"] = r.pressure_mbar;
    doc["temp_c"]        = r.temp_c;
    doc["pos_steps"]     = currentSteps;
    doc["pos_pct"]       = posPercent();
    doc["cal_active"]    = calActive;
    doc["hover_active"]  = hoverActive;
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
        moveToPosition(totalTravelSteps);
        sendStatus("extended");

    } else if (strcmp(cmd, "retract") == 0) {
        moveToPosition(0);
        sendStatus("retracted");

    } else if (strcmp(cmd, "home") == 0) {
        if (homeSteps < 0) sendStatus("no home set - run calibration first");
        else { moveToPosition(homeSteps); sendStatus("at home"); }

    } else if (strcmp(cmd, "step") == 0) {
        long n = doc["steps"] | 0L;
        if      (n > 0) moveSteps( n, +1);
        else if (n < 0) moveSteps(-n, -1);
        sendStatus("stepped");

    } else if (strcmp(cmd, "calibrate") == 0) {
        if (calActive) sendStatus("calibration already running");
        else startCalibration();

    } else if (strcmp(cmd, "abort") == 0) {
        missionAbort();
        sendStatus("aborted");

    } else {
        sendStatus("unknown cmd");
    }
}

// --- Loop ---

void commsLoop() {
    if (!wifiOk) return;

    if (!client || !client.connected()) {
        WiFiClient candidate = server.available();
        if (candidate) {
            client = candidate;
            inbuf  = "";
            Serial.println("Client connected");
            sendStatus("connected");
        }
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
