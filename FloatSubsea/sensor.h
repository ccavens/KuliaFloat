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

// Re-tare the depth reference to the current (in-air) absolute pressure. The MS5837
// converts pressure→depth by subtracting a fixed atmospheric reference; the library
// default (101300 Pa) is wrong by the local weather/altitude offset, which biases every
// depth reading. Call ONCE in air at boot (and via the topside "tare" command on the
// dock) to zero that bias. NEVER call while submerged — it would fold the water column
// into the reference and make every depth read ~0. Returns the new reference (Pa).
float sensorTare();
