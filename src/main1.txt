#include <Arduino.h>

#define DIR 32
#define STEP 33

constexpr int STEPS_PER_REV = 200;
constexpr int SPEED_MODE_REVS = 20;
constexpr unsigned int STEP_PULSE_US = 10;
constexpr unsigned int NORMAL_STEP_INTERVAL_US = 4000;
constexpr unsigned int SLOW_STEP_INTERVAL_MS = 100;
constexpr unsigned long MIN_STEP_INTERVAL_US = 1400; // ~214 RPM (safe below 216 RPM limit)
constexpr unsigned long MAX_STEP_INTERVAL_US = 10000;
constexpr unsigned long RAMP_START_INTERVAL_US = 2500;
constexpr int RAMP_STEPS = 200;
constexpr unsigned long PAUSE_MS = 2000;
constexpr unsigned long SPEED_PAUSE_MS = 500;

enum TestMode {
    MODE_AUTO,
    MODE_FORWARD_ONLY,
    MODE_REVERSE_ONLY,
    MODE_SLOW_CHECK,
    MODE_SPEED
};

TestMode currentMode = MODE_AUTO;
unsigned long speedIntervalUs = MIN_STEP_INTERVAL_US;

/**
 * Adjusts the Speed Mode step interval and prints the resulting RPM.
 */
void adjustSpeed(bool faster) {
    unsigned long delta = speedIntervalUs / 10;
    if (delta < 50) {
        delta = 50;
    }

    if (faster) {
        speedIntervalUs = (speedIntervalUs > MIN_STEP_INTERVAL_US + delta)
                              ? (speedIntervalUs - delta)
                              : MIN_STEP_INTERVAL_US;
    } else {
        speedIntervalUs = (speedIntervalUs + delta < MAX_STEP_INTERVAL_US)
                              ? (speedIntervalUs + delta)
                              : MAX_STEP_INTERVAL_US;
    }

    float rpm = 60000000.0f / (STEPS_PER_REV * (float)speedIntervalUs);
    Serial.printf("[Speed] Interval: %lu us (~%.1f RPM)%s\n",
                  speedIntervalUs,
                  rpm,
                  speedIntervalUs == MIN_STEP_INTERVAL_US
                      ? " [MAX]"
                      : (speedIntervalUs == MAX_STEP_INTERVAL_US ? " [MIN]" : ""));
}

/**
 * Checks Serial for mode commands and arrow-key speed controls.
 */
void pollSerialCommands() {
    enum EscState { ESC_NONE, ESC_GOT_ESC, ESC_GOT_BRACKET };
    static EscState escState = ESC_NONE;

    while (Serial.available() > 0) {
        int raw = Serial.read();

        if (escState == ESC_GOT_ESC) {
            if (raw == '[' || raw == 'O') {
                escState = ESC_GOT_BRACKET;
                continue;
            }
            escState = (raw == 0x1B) ? ESC_GOT_ESC : ESC_NONE;
            if (escState == ESC_GOT_ESC) {
                continue;
            }
        } else if (escState == ESC_GOT_BRACKET) {
            escState = ESC_NONE;
            if (raw == 'A' || raw == 'C') { // Up or Right arrow
                adjustSpeed(true);
            } else if (raw == 'B' || raw == 'D') { // Down or Left arrow
                adjustSpeed(false);
            }
            continue;
        }

        if (raw == 0x1B) {
            escState = ESC_GOT_ESC;
            continue;
        }

        char cmd = tolower(raw);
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
        } else if (cmd == 'm') {
            currentMode = MODE_SPEED;
            speedIntervalUs = MIN_STEP_INTERVAL_US;
            Serial.printf("\n[Mode] SPEED: %d revs fwd/rev at max speed (%lu us/step)\n",
                          SPEED_MODE_REVS, speedIntervalUs);
        } else if (cmd == '+' || cmd == '=') {
            adjustSpeed(true);
        } else if (cmd == '-' || cmd == '_') {
            adjustSpeed(false);
        }
    }
}

/**
 * Drives the stepper motor for the requested number of steps.
 * Applies a trapezoidal accel/decel ramp when useDynamicSpeed is true to prevent stalling.
 * Stops early if the user switches test mode over Serial.
 */
void stepMotor(int steps, bool dirHigh, unsigned long stepIntervalUs, bool useDynamicSpeed = false) {
    TestMode startMode = currentMode;
    digitalWrite(DIR, dirHigh ? HIGH : LOW);
    delayMicroseconds(20); // Allow A4988 DIR setup time before first STEP pulse

    int rampLen = (steps / 2 < RAMP_STEPS) ? (steps / 2) : RAMP_STEPS;

    for (int i = 0; i < steps; i++) {
        pollSerialCommands();
        if (currentMode != startMode) {
            return;
        }
        digitalWrite(STEP, HIGH);
        delayMicroseconds(STEP_PULSE_US);
        digitalWrite(STEP, LOW);

        unsigned long targetUs = useDynamicSpeed ? speedIntervalUs : stepIntervalUs;
        unsigned long intervalUs = targetUs;

        if (useDynamicSpeed && targetUs < RAMP_START_INTERVAL_US && rampLen > 0) {
            if (i < rampLen) {
                intervalUs = RAMP_START_INTERVAL_US -
                             ((RAMP_START_INTERVAL_US - targetUs) * (unsigned long)i) / (unsigned long)rampLen;
            } else if (i >= steps - rampLen) {
                int decelIdx = i - (steps - rampLen);
                intervalUs = targetUs +
                             ((RAMP_START_INTERVAL_US - targetUs) * (unsigned long)decelIdx) / (unsigned long)rampLen;
            }
        }

        if (intervalUs >= 1000) {
            delay(intervalUs / 1000);
            delayMicroseconds(intervalUs % 1000);
        } else {
            delayMicroseconds(intervalUs);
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
    Serial.println("Commands: [a] Auto cycle  [f] DIR=HIGH only  [r] DIR=LOW only  [s] Slow check  [m] Speed mode (20 revs fwd/rev)");
    Serial.println("Speed control (in Speed mode): Arrow Up/Right (or '+') = faster, Arrow Down/Left (or '-') = slower");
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

        case MODE_SPEED:
            Serial.printf("Speed mode: DIR = HIGH (%d revs @ %lu us/step)...\n",
                          SPEED_MODE_REVS, speedIntervalUs);
            stepMotor(SPEED_MODE_REVS * STEPS_PER_REV, true, speedIntervalUs, true);
            responsiveDelay(SPEED_PAUSE_MS);

            if (currentMode != MODE_SPEED) break;

            Serial.printf("Speed mode: DIR = LOW (%d revs @ %lu us/step)...\n",
                          SPEED_MODE_REVS, speedIntervalUs);
            stepMotor(SPEED_MODE_REVS * STEPS_PER_REV, false, speedIntervalUs, true);
            responsiveDelay(SPEED_PAUSE_MS);
            break;
    }
}
