#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// I2C pin configuration (ESP32)
constexpr int I2C_SDA_PIN = 14;
constexpr int I2C_SCL_PIN = 27;
constexpr uint32_t I2C_CLOCK_HZ = 20000;

// Timing constants
constexpr unsigned long SAMPLE_INTERVAL_US = 100000; // 100 Hz sensor fusion loop
constexpr unsigned long PRINT_INTERVAL_MS = 500;     // 20 Hz Serial output
constexpr int CALIBRATION_SAMPLES = 200;

enum OperatingMode {
    MODE_NORMAL, // Raw / unfiltered accelerometer angles & gyro rates
    MODE_KALMAN  // Kalman-filtered Roll & Pitch angles
};

/**
 * 1D Kalman Filter for angle estimation fusing accelerometer angle and gyroscope rate.
 */
struct Kalman1D {
    float Q_angle = 0.001f;
    float Q_bias = 0.003f;
    float R_measure = 0.03f;

    float angle = 0.0f;
    float bias = 0.0f;
    float P[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};

    void init(float startAngle) {
        angle = startAngle;
        bias = 0.0f;
        P[0][0] = 0.0f;
        P[0][1] = 0.0f;
        P[1][0] = 0.0f;
        P[1][1] = 0.0f;
    }

    float update(float newAngle, float newRate, float dt) {
        // 1. Predict state & error covariance
        float rate = newRate - bias;
        angle += dt * rate;

        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
        P[0][1] -= dt * P[1][1];
        P[1][0] -= dt * P[1][1];
        P[1][1] += Q_bias * dt;

        // 2. Innovation & Kalman gain
        float y = newAngle - angle;
        float S = P[0][0] + R_measure;
        float K0 = P[0][0] / S;
        float K1 = P[1][0] / S;

        // 3. Update state & covariance
        angle += K0 * y;
        bias += K1 * y;

        float P00_temp = P[0][0];
        float P01_temp = P[0][1];
        P[0][0] -= K0 * P00_temp;
        P[0][1] -= K0 * P01_temp;
        P[1][0] -= K1 * P00_temp;
        P[1][1] -= K1 * P01_temp;

        return angle;
    }
};

Adafruit_MPU6050 mpu;
OperatingMode currentMode = MODE_KALMAN;

Kalman1D kalmanRoll;
Kalman1D kalmanPitch;

float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

unsigned long lastSampleUs = 0;
unsigned long lastPrintMs = 0;

void computeAccelAngles(const sensors_event_t& accel, float& rollDeg, float& pitchDeg) {
    float ax = accel.acceleration.x;
    float ay = accel.acceleration.y;
    float az = accel.acceleration.z;

    rollDeg = atan2f(ay, az) * RAD_TO_DEG;
    pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
}

void calibrateSensor() {
    Serial.println("\n[Calibrating] Keep the MPU6050 flat and stationary...");
    double sumGx = 0.0;
    double sumGy = 0.0;
    double sumGz = 0.0;
    double sumRoll = 0.0;
    double sumPitch = 0.0;

    sensors_event_t accel, gyro, temp;
    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        mpu.getEvent(&accel, &gyro, &temp);
        sumGx += gyro.gyro.x * RAD_TO_DEG;
        sumGy += gyro.gyro.y * RAD_TO_DEG;
        sumGz += gyro.gyro.z * RAD_TO_DEG;

        float r = 0.0f, p = 0.0f;
        computeAccelAngles(accel, r, p);
        sumRoll += r;
        sumPitch += p;
        delay(5);
    }

    gyroBiasX = (float)(sumGx / CALIBRATION_SAMPLES);
    gyroBiasY = (float)(sumGy / CALIBRATION_SAMPLES);
    gyroBiasZ = (float)(sumGz / CALIBRATION_SAMPLES);

    float initRoll = (float)(sumRoll / CALIBRATION_SAMPLES);
    float initPitch = (float)(sumPitch / CALIBRATION_SAMPLES);
    kalmanRoll.init(initRoll);
    kalmanPitch.init(initPitch);

    lastSampleUs = micros();

    Serial.printf("[Calibrated] Gyro bias (deg/s): X=%.2f, Y=%.2f, Z=%.2f | Init Roll=%.2f, Pitch=%.2f\n",
                  gyroBiasX, gyroBiasY, gyroBiasZ, initRoll, initPitch);
}

void printHelp() {
    Serial.println("\n=== MPU6050 Sensor & Kalman Filter Test (SDA=33, SCL=32) ===");
    Serial.println("Mode selection via Serial escape sequences (Arrow keys) or keys:");
    Serial.println("  Arrow Up / Right  (ESC [ A / C) or [2] / [k] : Kalman Filter Mode (fused angle)");
    Serial.println("  Arrow Down / Left (ESC [ B / D) or [1] / [n] : Normal Mode (raw, unfiltered)");
    Serial.println("  [c] : Recalibrate gyro bias (keep sensor still)");
    Serial.println("  [h] : Show this help");
    Serial.println("==============================================================\n");
}

void setMode(OperatingMode mode) {
    if (currentMode == mode) {
        return;
    }
    currentMode = mode;
    if (currentMode == MODE_KALMAN) {
        Serial.println("\n[Mode] KALMAN FILTER (accurate fused Roll & Pitch)");
    } else {
        Serial.println("\n[Mode] NORMAL (raw unfiltered angles & sensor readings)");
    }
}

/**
 * Parses Serial input including ANSI escape sequences (Arrow Up/Down/Left/Right)
 * to switch between Normal and Kalman Filter modes.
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
            if (raw == 'A' || raw == 'C') { // Arrow Up or Right -> Kalman Mode
                setMode(MODE_KALMAN);
            } else if (raw == 'B' || raw == 'D') { // Arrow Down or Left -> Normal Mode
                setMode(MODE_NORMAL);
            }
            continue;
        }

        if (raw == 0x1B) {
            escState = ESC_GOT_ESC;
            continue;
        }

        char cmd = (char)tolower(raw);
        if (cmd == '1' || cmd == 'n') {
            setMode(MODE_NORMAL);
        } else if (cmd == '2' || cmd == 'k') {
            setMode(MODE_KALMAN);
        } else if (cmd == 'c') {
            calibrateSensor();
        } else if (cmd == 'h' || cmd == '?') {
            printHelp();
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(I2C_CLOCK_HZ);

    Serial.println("\nInitializing MPU6050 on SDA=33, SCL=32...");
    while (!mpu.begin(MPU6050_I2CADDR_DEFAULT, &Wire)) {
        Serial.println("[Error] Failed to find MPU6050! Check wiring (SDA=33, SCL=32, VCC, GND). Retrying...");
        delay(1000);
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    printHelp();
    calibrateSensor();
    Serial.println("[Mode] KALMAN FILTER (default)");
}

void loop() {
    pollSerialCommands();

    unsigned long nowUs = micros();
    if (nowUs - lastSampleUs < SAMPLE_INTERVAL_US) {
        return;
    }

    float dt = (float)(nowUs - lastSampleUs) / 1000000.0f;
    lastSampleUs = nowUs;

    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);

    float rawRoll = 0.0f;
    float rawPitch = 0.0f;
    computeAccelAngles(accel, rawRoll, rawPitch);

    float gxDeg = gyro.gyro.x * RAD_TO_DEG - gyroBiasX;
    float gyDeg = gyro.gyro.y * RAD_TO_DEG - gyroBiasY;

    // Continuously update Kalman filters so switching modes gives an immediate accurate reading
    float fusedRoll = kalmanRoll.update(rawRoll, gxDeg, dt);
    float fusedPitch = kalmanPitch.update(rawPitch, gyDeg, dt);

    unsigned long nowMs = millis();
    if (nowMs - lastPrintMs >= PRINT_INTERVAL_MS) {
        lastPrintMs = nowMs;

        if (currentMode == MODE_NORMAL) {
            Serial.printf("[NORMAL] Roll: %7.2f deg | Pitch: %7.2f deg | Accel(m/s^2): %6.2f, %6.2f, %6.2f | Gyro(deg/s): %6.2f, %6.2f\n",
                          rawRoll, rawPitch,
                          accel.acceleration.x, accel.acceleration.y, accel.acceleration.z,
                          gyro.gyro.x * RAD_TO_DEG, gyro.gyro.y * RAD_TO_DEG);
        } else {
            Serial.printf("[KALMAN] Roll: %7.2f deg | Pitch: %7.2f deg | RawRoll: %7.2f | RawPitch: %7.2f | Temp: %.1f C\n",
                          fusedRoll, fusedPitch, rawRoll, rawPitch, temp.temperature);
        }
    }
}
