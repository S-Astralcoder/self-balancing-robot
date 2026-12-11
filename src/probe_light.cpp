#include "probe_methods.h"
#include <MPU6050_light.h>

bool testMpuLight(TwoWire& wire,
                  float& ax, float& ay, float& az,
                  float& gx, float& gy, float& gz,
                  float& tempC,
                  byte& statusOut) {
    MPU6050 mpu(wire);
    statusOut = mpu.begin(); // 0 = success (only probes 0x68)
    if (statusOut != 0) {
        return false;
    }
    mpu.update();
    ax = mpu.getAccX();
    ay = mpu.getAccY();
    az = mpu.getAccZ();
    gx = mpu.getGyroX();
    gy = mpu.getGyroY();
    gz = mpu.getGyroZ();
    tempC = mpu.getTemp();
    return true;
}
