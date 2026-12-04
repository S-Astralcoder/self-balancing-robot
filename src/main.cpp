#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#define MOTOR1_DIR 22
#define MOTOR1_STEP 23

#define MOTOR2_DIR 32
#define MOTOR2_STEP 33

#define MPU_SCL 14
#define MPU_SDA 27

#define POWER_TOGGLE 25



Adafruit_MPU6050 mpu;


void setup(){
    Serial.begin(115200);

    Wire.begin(MPU_SDA, MPU_SCL);

    if (!mpu.begin(0x68, &Wire)){
        Serial.println("Unable to find MPU Sensor connection!");
        while (1) {
            delay(100);
        }
    }

    pinMode(MOTOR1_DIR, OUTPUT);
    pinMode(MOTOR2_DIR, OUTPUT);
    pinMode(MOTOR1_STEP, OUTPUT);
    pinMode(MOTOR2_STEP, OUTPUT);

    pinMode(POWER_TOGGLE, INPUT_PULLUP);

}


void loop(){

}
