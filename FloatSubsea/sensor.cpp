#include <Arduino.h>
#include <Wire.h>
#include <MS5837.h>
#include "config.h"
#include "sensor.h"

// =================================================================================
// sensor.cpp — Blue Robotics Bar02 (MS5837-02BA) depth/pressure/temperature.
// =================================================================================

static MS5837 sensor;
bool sensorOk = false;

bool sensorInit() {
    Wire.begin();
    if (!sensor.init()) {
        Serial.println("MS5837 FAILED — depth readings will read 0");
        sensorOk = false;
        return false;
    }
    sensor.setModel(MS5837::MS5837_02BA);
    sensor.setFluidDensity(FLUID_DENSITY);
    sensorOk = true;
    Serial.println("MS5837 OK");
    return true;
}

SensorReading readSensor() {
    SensorReading r = {0.0f, 0.0f, 0.0f};
    if (!sensorOk) return r;
    sensor.read();
    r.depth_m       = sensor.depth();
    r.pressure_mbar = sensor.pressure();
    r.temp_c        = sensor.temperature();
    return r;
}
