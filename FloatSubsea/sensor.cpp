#include <Arduino.h>
#include <Wire.h>
// MS5837.h/.cpp are vendored into this sketch (BlueRobotics upstream master):
// the library-manager 1.1.1 release declares members named D1/D2, which collide
// with the Portenta core's D1/D2 pin macros and fail to compile on this board.
#include "MS5837.h"
#include "config.h"
#include "sensor.h"

// =================================================================================
// sensor.cpp — Blue Robotics Bar02 (MS5837-02BA) depth/pressure/temperature.
// =================================================================================

// Bar02 on its own I2C bus (I2C2): SDA PH_12 (header pin 3), SCL PH_11 (header pin 5).
// Separate from the Tic's bus (WireTic) in stepper.cpp.
arduino::MbedI2C WireBar(PH_12, PH_11);   // SDA, SCL

static MS5837 sensor;
bool sensorOk = false;

// Atmospheric reference (Pa) subtracted from absolute pressure to get depth. Seeded with
// the MS5837 library's default; sensorTare() overwrites it with a real in-air reading.
static float atmPa = 101300.0f;
static const float GRAVITY_M_S2 = 9.80665f;

bool sensorInit() {
    WireBar.begin();
    if (!sensor.init(WireBar)) {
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
    r.pressure_mbar = sensor.pressure();              // mbar (02BA model)
    r.temp_c        = sensor.temperature();
    // Compute depth ourselves instead of sensor.depth(), which hardcodes a 101300 Pa
    // atmospheric reference. Using the tared atmPa removes the weather/altitude bias.
    // 1 mbar = 100 Pa, so pressure_mbar*100 is absolute pressure in Pa.
    r.depth_m       = (r.pressure_mbar * 100.0f - atmPa) / (FLUID_DENSITY * GRAVITY_M_S2);
    return r;
}

float sensorTare() {
    if (!sensorOk) return atmPa;
    // Average several reads to beat down sensor noise on the reference.
    const int N = 10;
    float acc = 0.0f;
    for (int i = 0; i < N; i++) {
        sensor.read();
        acc += sensor.pressure() * 100.0f;   // mbar → Pa
        delay(25);
    }
    atmPa = acc / (float)N;
    Serial.print("Sensor tared: atmospheric reference = ");
    Serial.print(atmPa);
    Serial.println(" Pa");
    return atmPa;
}
