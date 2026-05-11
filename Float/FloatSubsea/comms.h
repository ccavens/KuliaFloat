#pragma once
#include <Arduino.h>
#include "sensor.h"

// =================================================================================
// comms.h — WiFi AP, TCP server, JSON send/receive, command dispatch.
// =================================================================================

// False if WiFi AP failed to start. Send functions no-op when false.
extern bool wifiOk;

// Returns false on AP startup failure — non-fatal, motor and sensor still run.
bool commsInit();

// Accept new TCP clients and drain/dispatch incoming bytes. Call every loop().
void commsLoop();

// Send a raw newline-terminated string. No-ops if no client connected.
void sendLine(const char* s);

// Outbound message helpers.
void sendStatus(const char* msg);
void sendTelemetry(const SensorReading& r);
