#include <Arduino.h>

#define DIR 32
#define STEP 33

constexpr int STEPS_PER_REV = 200;
constexpr unsigned int STEP_PULSE_US = 10;
constexpr unsigned int NORMAL_STEP_INTERVAL_US = 4000;
constexpr unsigned int SLOW_STEP_INTERVAL_MS = 100;
constexpr unsigned long PAUSE_MS = 2000;

enum TestMode {
    MODE_AUTO,
    MODE_FORWARD_ONLY,
    MODE_REVERSE_ONLY,
    MODE_SLOW_CHECK
};

TestMode currentMode = MODE_AUTO;

/**
 * Checks Serial for single-character mode commands and updates currentMode.
 */
void pollSerialCommands() {
    while (Serial.available() > 0) {
        char cmd = tolower(Serial.read());
        if (cmd == 'a') {
            currentMode = MODE_AUTO;
            Serial.println("\n[Mode] AUTO: Alternating DIR=HIGH and DIR=LOW");
        } else if (cmd == 'f') {
            currentMode = MODE_FORWARD_ONLY;
            Serial.println("\n[Mode] DIR=HIGH only (check forward direction)");
        } else if (cmd == 'r') {
            currentMode = MODE_REVERSE_ONLY;
            Serial.println("\n[Mode] DIR=LOW only (check reverse direction)");
        } else if (cmd == 's') {
            currentMode = MODE_SLOW_CHECK;
            Serial.println("\n[Mode] SLOW CHECK: 20 steps at 100ms/step (inspect for jitter/missed steps)");
        }
    }
}

/**
 * Drives the stepper motor for the requested number of steps.
 * Stops early if the user switches test mode over Serial.
 */
void stepMotor(int steps, bool dirHigh, unsigned long stepIntervalUs) {
    TestMode startMode = currentMode;
    digitalWrite(DIR, dirHigh ? HIGH : LOW);
    delayMicroseconds(20); // Allow A4988 DIR setup time before first STEP pulse

    for (int i = 0; i < steps; i++) {
        pollSerialCommands();
        if (currentMode != startMode) {
            return;
        }
        digitalWrite(STEP, HIGH);
        delayMicroseconds(STEP_PULSE_US);
        digitalWrite(STEP, LOW);

        if (stepIntervalUs >= 1000) {
            delay(stepIntervalUs / 1000);
            delayMicroseconds(stepIntervalUs % 1000);
        } else {
            delayMicroseconds(stepIntervalUs);
        }
    }
}

/**
 * Waits for durationMs while still responding to Serial commands.
 */
void responsiveDelay(unsigned long durationMs) {
    unsigned long start = millis();
    while (millis() - start < durationMs) {
        pollSerialCommands();
        delay(10);
    }
}

void printWiringGuide() {
    Serial.println("\n=== Stepper Wiring & Direction Test (DIR=32, STEP=33) ===");
    Serial.println("Commands: [a] Auto cycle  [f] DIR=HIGH only  [r] DIR=LOW only  [s] Slow step check");
    Serial.println("What to observe:");
    Serial.println(" - Smooth rotation, opposite direction than expected: swap 1A & 1B (or invert DIR in code).");
    Serial.println(" - Vibrates/buzzes in place or jitters back & forth: Coil A (1A/1B) and Coil B (2A/2B) are mixed.");
    Serial.println(" - Weak torque or stuttering: loose wire or one coil open-circuit.");
    Serial.println("=========================================================\n");
}

void setup() {
    Serial.begin(115200);

    pinMode(DIR, OUTPUT);
    pinMode(STEP, OUTPUT);
    digitalWrite(DIR, LOW);
    digitalWrite(STEP, LOW);

    delay(500);
    printWiringGuide();
}

void loop() {
    pollSerialCommands();

    switch (currentMode) {
        case MODE_AUTO:
            Serial.println("Testing DIR = HIGH (1 rev) -> note CW or CCW...");
            stepMotor(STEPS_PER_REV, true, NORMAL_STEP_INTERVAL_US);
            responsiveDelay(PAUSE_MS);

            if (currentMode != MODE_AUTO) break;

            Serial.println("Testing DIR = LOW  (1 rev) -> should be opposite...");
            stepMotor(STEPS_PER_REV, false, NORMAL_STEP_INTERVAL_US);
            responsiveDelay(PAUSE_MS);
            break;

        case MODE_FORWARD_ONLY:
            Serial.println("DIR = HIGH (1 rev)...");
            stepMotor(STEPS_PER_REV, true, NORMAL_STEP_INTERVAL_US);
            responsiveDelay(1000);
            break;

        case MODE_REVERSE_ONLY:
            Serial.println("DIR = LOW (1 rev)...");
            stepMotor(STEPS_PER_REV, false, NORMAL_STEP_INTERVAL_US);
            responsiveDelay(1000);
            break;

        case MODE_SLOW_CHECK:
            Serial.println("Slow check DIR = HIGH (20 steps)...");
            stepMotor(20, true, SLOW_STEP_INTERVAL_MS * 1000UL);
            responsiveDelay(1000);

            if (currentMode != MODE_SLOW_CHECK) break;

            Serial.println("Slow check DIR = LOW (20 steps)...");
            stepMotor(20, false, SLOW_STEP_INTERVAL_MS * 1000UL);
            responsiveDelay(1000);
            break;
    }
}
