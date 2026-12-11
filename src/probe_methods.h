#pragma once

#include <Arduino.h>
#include <Wire.h>

/**
 * Method 4: Test MPU6050 using the MPU6050_light library (0x68 only).
 */
bool testMpuLight(TwoWire& wire,
                  float& ax, float& ay, float& az,
                  float& gx, float& gy, float& gz,
                  float& tempC,
                  byte& statusOut);

/**
 * Method 5: Test MPU6050 using the Electronic Cats (I2Cdev) MPU6050 library.
 */
bool testMpuEcats(uint8_t addr, TwoWire& wire,
                  uint8_t& devIdOut,
                  int16_t& ax, int16_t& ay, int16_t& az,
                  int16_t& gx, int16_t& gy, int16_t& gz,
                  bool& connOk);
