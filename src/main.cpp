#include <Arduino.h>
#include <Wire.h>
#include "probe_methods.h"

// Primary I2C pin configuration (ESP32 DevKit V1)
constexpr int PRIMARY_SDA_PIN = 33;
constexpr int PRIMARY_SCL_PIN = 32;

// Common ESP32 I2C pin pairs to auto-probe if primary pins fail
struct PinPair {
    int sda;
    int scl;
    const char* label;
};

constexpr PinPair CANDIDATE_PAIRS[] = {
    {PRIMARY_SDA_PIN, PRIMARY_SCL_PIN, "Configured (SDA=14, SCL=27)"},
    {27, 14, "Swapped (SDA=27, SCL=14)"},
    {21, 22, "ESP32 Default (SDA=21, SCL=22)"},
    {33, 32, "Original main.cpp (SDA=33, SCL=32)"},
    {26, 25, "Alt (SDA=26, SCL=25)"},
    {25, 26, "Alt (SDA=25, SCL=26)"},
    {16, 17, "Alt (SDA=16, SCL=17)"},
    {4, 5, "Alt (SDA=4, SCL=5)"}
};

constexpr uint32_t CLOCK_SPEEDS[] = {100000, 400000, 20000};
constexpr uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t MPU_REG_WHO_AM_I = 0x75;

int activeSda = -1;
int activeScl = -1;
uint8_t activeAddr = 0;
unsigned long lastStreamMs = 0;
unsigned long lastRetryMs = 0;

bool isValidBidirectionalGpio(int pin, const char*& reasonOut) {
    if (pin < 0 || pin > 39) {
        reasonOut = "out of ESP32 GPIO range (0..39)";
        return false;
    }
    if (pin >= 6 && pin <= 11) {
        reasonOut = "connected to internal SPI flash (GPIO 6-11)";
        return false;
    }
    if (pin >= 24 && pin <= 31) {
        reasonOut = "not broken out / internal flash on ESP32-WROOM-32 (GPIO 24-31)";
        return false;
    }
    if (pin >= 34 && pin <= 39) {
        reasonOut = "input-only on ESP32 (cannot drive I2C clock/data)";
        return false;
    }
    reasonOut = "valid";
    return true;
}

const char* wireErrorText(uint8_t err) {
    switch (err) {
        case 0: return "OK (ACK)";
        case 1: return "ERR 1 (data too long)";
        case 2: return "ERR 2 (NACK on address - no device / wrong addr)";
        case 3: return "ERR 3 (NACK on data)";
        case 4: return "ERR 4 (bus error / SDA or SCL stuck / no pullup)";
        case 5: return "ERR 5 (timeout - SCL held low or bad pin)";
        default: return "ERR (unknown)";
    }
}

const char* whoAmIDescription(uint8_t id) {
    switch (id) {
        case 0x68: return "Genuine MPU6050 (0x68)";
        case 0x69: return "MPU6050 variant (0x69)";
        case 0x70: return "MPU6500 / MPU6050-clone (0x70 - Adafruit rejects this!)";
        case 0x71: return "MPU9250 (0x71 - Adafruit rejects this!)";
        case 0x73: return "MPU9255 (0x73)";
        case 0x98: return "ICM-20689 / clone (0x98)";
        default:   return "Unknown/Clone chip ID";
    }
}

bool rawReadBytes(uint8_t addr, uint8_t reg, uint8_t count, uint8_t* buf) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    uint8_t received = Wire.requestFrom((int)addr, (int)count, (int)true);
    if (received != count) {
        return false;
    }
    for (uint8_t i = 0; i < count; i++) {
        buf[i] = Wire.read();
    }
    return true;
}

bool rawWriteByte(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission(true) == 0;
}

void method1_CheckBusLines(int sda, int scl) {
    Serial.printf("\n[Method 1] Electrical Line Check (SDA=%d, SCL=%d)\n", sda, scl);
    pinMode(sda, INPUT_PULLUP);
    pinMode(scl, INPUT_PULLUP);
    delay(5);
    int sdaLevel = digitalRead(sda);
    int sclLevel = digitalRead(scl);
    Serial.printf("  Idle levels (with INPUT_PULLUP): SDA=%s, SCL=%s\n",
                  sdaLevel ? "HIGH (OK)" : "LOW (SHORT/UNPOWERED!)",
                  sclLevel ? "HIGH (OK)" : "LOW (SHORT/UNPOWERED!)");
    if (!sdaLevel || !sclLevel) {
        Serial.println("  -> HINT: A LOW idle line usually means GND/VCC swapped, sensor unpowered (no 3.3V), or a short to GND.");
    }
}

uint8_t method2_ScanBus(int sda, int scl, uint32_t clockHz, uint8_t& firstFoundOut) {
    Wire.end();
    Wire.begin(sda, scl);
    Wire.setClock(clockHz);
    Wire.setTimeOut(50);

    uint8_t foundCount = 0;
    firstFoundOut = 0;

    Serial.printf("  Scanning 0x01..0x7E @ %lu Hz: ", (unsigned long)clockHz);
    for (uint8_t addr = 0x01; addr <= 0x7E; addr++) {
        Wire.beginTransmission(addr);
        uint8_t err = Wire.endTransmission(true);
        if (err == 0) {
            if (foundCount == 0) {
                firstFoundOut = addr;
            }
            foundCount++;
            Serial.printf("0x%02X ", addr);
        }
    }
    if (foundCount == 0) {
        Serial.print("(none)");
    }
    Serial.println();

    // Explicit check on 0x68 and 0x69 to show exact I2C error code
    for (uint8_t probeAddr : {uint8_t(0x68), uint8_t(0x69)}) {
        Wire.beginTransmission(probeAddr);
        uint8_t err = Wire.endTransmission(true);
        Serial.printf("    Probe 0x%02X -> %s\n", probeAddr, wireErrorText(err));
    }
    return foundCount;
}

bool method3_RawWireProbe(uint8_t addr) {
    Serial.printf("\n[Method 3] Raw Wire Register Probe at 0x%02X (No Library)\n", addr);
    uint8_t whoAmI = 0;
    if (!rawReadBytes(addr, MPU_REG_WHO_AM_I, 1, &whoAmI)) {
        Serial.println("  [FAIL] Could not read WHO_AM_I (0x75).");
        return false;
    }
    Serial.printf("  WHO_AM_I (0x75) = 0x%02X -> %s\n", whoAmI, whoAmIDescription(whoAmI));

    uint8_t pwr1 = 0xFF;
    if (rawReadBytes(addr, MPU_REG_PWR_MGMT_1, 1, &pwr1)) {
        Serial.printf("  PWR_MGMT_1 (0x6B) before wake = 0x%02X (SLEEP=%d)\n", pwr1, (pwr1 >> 6) & 0x01);
    }

    if (!rawWriteByte(addr, MPU_REG_PWR_MGMT_1, 0x00)) {
        Serial.println("  [FAIL] Could not write PWR_MGMT_1 (0x6B) = 0x00 to wake sensor.");
        return false;
    }
    delay(20);

    uint8_t raw[14] = {0};
    if (!rawReadBytes(addr, MPU_REG_ACCEL_XOUT_H, 14, raw)) {
        Serial.println("  [FAIL] Could not read 14 sensor bytes (0x3B..0x48).");
        return false;
    }

    int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t tempRaw = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

    float tempC = (tempRaw / 340.0f) + 36.53f;
    Serial.printf("  [OK] Raw Accel=(%d, %d, %d) [%.2fg, %.2fg, %.2fg] | Gyro=(%d, %d, %d) | Temp=%.1f C\n",
                  ax, ay, az,
                  ax / 16384.0f, ay / 16384.0f, az / 16384.0f,
                  gx, gy, gz, tempC);
    return true;
}

void runAllMethodsOnPins(int sda, int scl, uint8_t addr) {
    method3_RawWireProbe(addr);

    // Method 4: MPU6050_light (supports 0x68 only)
    Serial.println("\n[Method 4] MPU6050_light Library (rfetick/MPU6050_light, addr=0x68)");
    if (addr != 0x68) {
        Serial.printf("  [SKIP] MPU6050_light hardcodes 0x68, but device is at 0x%02X.\n", addr);
    } else {
        float ax, ay, az, gx, gy, gz, tempC;
        byte status = 255;
        if (testMpuLight(Wire, ax, ay, az, gx, gy, gz, tempC, status)) {
            Serial.printf("  [OK] status=0 | Accel(g): %.2f, %.2f, %.2f | Gyro(deg/s): %.2f, %.2f, %.2f | Temp: %.1f C\n",
                          ax, ay, az, gx, gy, gz, tempC);
        } else {
            Serial.printf("  [FAIL] mpu.begin() returned status=%d (0=OK, 1=too long, 2=NACK addr, 3=NACK data, 4=bus err)\n", status);
        }
    }

    // Method 5: Electronic Cats MPU6050 (I2Cdev)
    Serial.printf("\n[Method 5] Electronic Cats MPU6050 Library (I2Cdev) at 0x%02X\n", addr);
    uint8_t devId = 0;
    int16_t ax, ay, az, gx, gy, gz;
    bool connOk = false;
    testMpuEcats(addr, Wire, devId, ax, ay, az, gx, gy, gz, connOk);
    Serial.printf("  getDeviceID() = 0x%02X (expects 0x34 for genuine MPU6050) | testConnection() = %s\n",
                  devId, connOk ? "PASS" : "FAIL");
    Serial.printf("  getMotion6()  = Accel(%d, %d, %d) Gyro(%d, %d, %d)\n", ax, ay, az, gx, gy, gz);

    activeSda = sda;
    activeScl = scl;
    activeAddr = addr;
}

void runFullDiagnostics() {
    activeSda = -1;
    activeScl = -1;
    activeAddr = 0;

    Serial.println("\n================================================================");
    Serial.println("   MPU6050 REAL-WORLD MULTI-METHOD DIAGNOSTIC (ESP32)");
    Serial.println("================================================================");

    // Step 0: Validate configured primary pins
    const char* sdaReason = nullptr;
    const char* sclReason = nullptr;
    bool sdaValid = isValidBidirectionalGpio(PRIMARY_SDA_PIN, sdaReason);
    bool sclValid = isValidBidirectionalGpio(PRIMARY_SCL_PIN, sclReason);

    Serial.printf("[Config Check] PRIMARY_SDA=%d (%s), PRIMARY_SCL=%d (%s)\n",
                  PRIMARY_SDA_PIN, sdaReason, PRIMARY_SCL_PIN, sclReason);

    if (!sdaValid || !sclValid) {
        Serial.println("[ERROR] One or more configured I2C pins cannot be used on ESP32-WROOM-32!");
        Serial.println("        -> Auto-scanning safe candidate ESP32 I2C pin pairs instead...\n");
    }

    for (const auto& pair : CANDIDATE_PAIRS) {
        const char* r1 = nullptr;
        const char* r2 = nullptr;
        if (!isValidBidirectionalGpio(pair.sda, r1) || !isValidBidirectionalGpio(pair.scl, r2)) {
            Serial.printf("[Skip] %s -> invalid GPIO (%s / %s)\n", pair.label, r1, r2);
            continue;
        }

        Serial.printf("\n--- Testing %s: SDA=%d, SCL=%d ---", pair.label, pair.sda, pair.scl);
        method1_CheckBusLines(pair.sda, pair.scl);

        Serial.println("\n[Method 2] Multi-Speed I2C Bus Scan");
        uint8_t foundAddr = 0;
        for (uint32_t clk : CLOCK_SPEEDS) {
            uint8_t first = 0;
            uint8_t count = method2_ScanBus(pair.sda, pair.scl, clk, first);
            if (count > 0 && foundAddr == 0) {
                foundAddr = first;
            }
        }

        if (foundAddr != 0) {
            Serial.printf("\n[FOUND!] I2C device responded at 0x%02X on SDA=%d, SCL=%d!\n",
                          foundAddr, pair.sda, pair.scl);
            // Re-init at 100 kHz for reliable library testing
            Wire.end();
            Wire.begin(pair.sda, pair.scl);
            Wire.setClock(100000);
            runAllMethodsOnPins(pair.sda, pair.scl, foundAddr);
            Serial.println("\n[Live Stream] Streaming raw Wire data every 500ms. Press [r] to re-run diagnostics.");
            return;
        }
    }

    Serial.println("\n[RESULT] No I2C device found on any tested pin pair!");
    Serial.println("Real-World Hardware Checklist:");
    Serial.println("  1. Pinout: Use valid GPIOs (e.g., SDA=21/SCL=22 or SDA=27/SCL=14). Never use GPIO 28-31.");
    Serial.println("  2. Power:  Connect MPU6050 VCC -> 3.3V (NOT Vin/5V if board lacks 3.3V LDO, or check LED is ON) & GND -> ESP32 GND.");
    Serial.println("  3. Swap:   Try swapping SDA and SCL wires.");
    Serial.println("  4. AD0:    Tie AD0 to GND (0x68) or 3.3V (0x69); do not leave floating if noisy.");
    Serial.println("  5. Pullups: Most GY-521 boards have 4.7k pull-ups; if bare chip, add 4.7k resistors to 3.3V.");
    Serial.println("Retrying full scan in 5 seconds (or press [r] now)...");
}

void setup() {
    Serial.begin(115200);
    delay(500);
    runFullDiagnostics();
    lastRetryMs = millis();
}

void loop() {
    while (Serial.available() > 0) {
        char c = (char)tolower(Serial.read());
        if (c == 'r') {
            runFullDiagnostics();
            lastRetryMs = millis();
        }
    }

    unsigned long now = millis();
    if (activeAddr == 0) {
        if (now - lastRetryMs >= 5000) {
            lastRetryMs = now;
            runFullDiagnostics();
        }
        return;
    }

    if (now - lastStreamMs >= 500) {
        lastStreamMs = now;
        uint8_t raw[14] = {0};
        if (rawReadBytes(activeAddr, MPU_REG_ACCEL_XOUT_H, 14, raw)) {
            int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
            int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
            int16_t az = (int16_t)((raw[4] << 8) | raw[5]);
            int16_t gx = (int16_t)((raw[8] << 8) | raw[9]);
            int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);
            int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);
            Serial.printf("[LIVE SDA=%d SCL=%d @0x%02X] Accel(g): %6.2f, %6.2f, %6.2f | Gyro(deg/s): %7.2f, %7.2f, %7.2f\n",
                          activeSda, activeScl, activeAddr,
                          ax / 16384.0f, ay / 16384.0f, az / 16384.0f,
                          gx / 131.0f, gy / 131.0f, gz / 131.0f);
        } else {
            Serial.printf("[WARN] Lost connection to 0x%02X on SDA=%d, SCL=%d! Press [r] to re-scan.\n",
                          activeAddr, activeSda, activeScl);
            activeAddr = 0;
            lastRetryMs = now;
        }
    }
}
