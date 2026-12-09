#include <Arduino.h>

#define DIR 32
#define STEP 33

constexpr int STEPS_PER_REV = 200;
constexpr unsigned int STEP_PULSE_US = 10;
constexpr unsigned int STEP_INTERVAL_US = 2000;
constexpr unsigned long PAUSE_MS = 1000;

/**
 * Drives the stepper motor a given number of steps in the specified direction.
 */
void stepMotor(int steps, bool forward, unsigned int stepIntervalUs) {
    digitalWrite(DIR, forward ? HIGH : LOW);
    delayMicroseconds(20); // Allow A4988 DIR setup time before first STEP pulse

    for (int i = 0; i < steps; i++) {
        digitalWrite(STEP, HIGH);
        delayMicroseconds(STEP_PULSE_US);
        digitalWrite(STEP, LOW);
        delayMicroseconds(stepIntervalUs);
    }
}

void setup() {
    Serial.begin(115200);

    pinMode(DIR, OUTPUT);
    pinMode(STEP, OUTPUT);
    digitalWrite(DIR, LOW);
    digitalWrite(STEP, LOW);

    Serial.println("Stepper motor test initialized (DIR=32, STEP=33)");
}

void loop() {
    Serial.println("Stepping forward (1 revolution)...");
    stepMotor(STEPS_PER_REV, true, STEP_INTERVAL_US);
    delay(PAUSE_MS);

    Serial.println("Stepping reverse (1 revolution)...");
    stepMotor(STEPS_PER_REV, false, STEP_INTERVAL_US);
    delay(PAUSE_MS);
}
