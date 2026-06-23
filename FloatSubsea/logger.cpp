#include <Arduino.h>
#include <ArduinoJson.h>
#include <mbed.h>        // watchdog kick during the blocking dump
#include "config.h"
#include "logger.h"
#include "comms.h"

// =================================================================================
// logger.cpp — Fixed-size bounded buffer of mission samples (fills once, see logger.h).
// =================================================================================

struct LogSample {
    uint32_t t_ms;
    float    depth_m;
    float    pressure_mbar;
};

static LogSample logBuf[MAX_SAMPLES];
static int       logCount = 0;

void logSample(const SensorReading& r) {
    // Stop appending when full rather than overwriting — a single profile pair is
    // far shorter than MAX_SAMPLES (600 s @ 1 Hz), so the cap should never be hit
    // during a real run; if it is, the early samples are the ones worth keeping.
    if (logCount < MAX_SAMPLES) {
        logBuf[logCount++] = { (uint32_t)millis(), r.depth_m, r.pressure_mbar };
    }
}

void logClear() {
    logCount = 0;
}

void logDump() {
    for (int i = 0; i < logCount; i++) {
        // A half-open client can stall each TCP write up to the socket timeout;
        // without kicks a full 600-sample dump would trip the 10 s watchdog and
        // the reset would erase the very RAM buffer being dumped.
        mbed::Watchdog::get_instance().kick();
        StaticJsonDocument<192> doc;
        doc["type"]          = "log";
        doc["company"]       = COMPANY_NUM;
        doc["idx"]           = i;
        doc["t_ms"]          = logBuf[i].t_ms;
        doc["depth_m"]       = logBuf[i].depth_m;
        doc["pressure_mbar"] = logBuf[i].pressure_mbar;
        char buf[192];
        serializeJson(doc, buf);
        sendLine(buf);
        delay(5);  // pace the stream so the TCP buffer doesn't overrun
    }

    StaticJsonDocument<64> done;
    done["type"]  = "log_done";
    done["count"] = logCount;
    char buf[64];
    serializeJson(done, buf);
    sendLine(buf);
}
