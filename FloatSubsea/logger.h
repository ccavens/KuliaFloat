#pragma once
#include <Arduino.h>
#include "sensor.h"

// =================================================================================
// logger.h — Onboard fixed bounded buffer for mission depth/pressure samples.
// (Fills once up to MAX_SAMPLES and then stops; it does NOT overwrite oldest — not a ring.)
//
// WiFi does not propagate underwater, so packets sent live during a dive are lost.
// We buffer samples on the float during the mission and dump them topside (over the
// get_log command) once the float has surfaced and reconnected.
// =================================================================================

// Append one sample. No-op once the buffer is full (MAX_SAMPLES). Cheap — safe to
// call every tick while a mission is active.
void logSample(const SensorReading& r);

// Reset the buffer. Call at the start of every competition/test run.
void logClear();

// Stream the whole buffer topside as newline-delimited JSON "log" packets, then a
// final "log_done" packet. Called from handleCommand("get_log") after surfacing.
void logDump();
