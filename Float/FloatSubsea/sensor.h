#pragma once
#include <Arduino.h>

// =================================================================================
// sensor.h — Blue Robotics Bar02 (MS5837-02BA) depth/pressure/temperature.
// =================================================================================

struct SensorReading {
    float depth_m;
    float pressure_mbar;
    float temp_c;
};

// False if init failed. readSensor() returns zeroes when false.
extern bool sensorOk;

// Returns false on I2C failure — non-fatal, other modules keep running.
bool sensorInit();

SensorReading readSensor();
