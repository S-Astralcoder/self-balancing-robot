#include "probe_methods.h"
#include <MPU6050.h>

bool testMpuEcats(uint8_t addr, TwoWire& wire,
                  uint8_t& devIdOut,
                  int16_t& ax, int16_t& ay, int16_t& az,
                  int16_t& gx, int16_t& gy, int16_t& gz,
                  bool& connOk) {
    MPU6050 mpu(addr, &wire);
    mpu.initialize();
    devIdOut = mpu.getDeviceID();
    connOk = mpu.testConnection();
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    return connOk;
}
