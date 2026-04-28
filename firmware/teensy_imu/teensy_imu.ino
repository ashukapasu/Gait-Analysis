/*
 * ============================================================
 *  Gait Analysis System — Teensy 4.1 Firmware
 *  Version: 1.1  |  April 2026
 *  FIXED: S6 SoftWire init (buffers, full reset, PAGE_ID, UNIT_SEL)
 * ============================================================
 *
 *  Sensor → I2C Bus → Address mapping:
 *    S0  Pelvis       Wire2   SDA=25  SCL=24   0x28
 *    S1  Left Thigh   Wire    SDA=18  SCL=19   0x28
 *    S2  Right Thigh  Wire1   SDA=17  SCL=16   0x29
 *    S3  Left Calf    Wire    SDA=18  SCL=19   0x29
 *    S4  Right Calf   Wire2   SDA=25  SCL=24   0x29
 *    S5  Left Foot    Wire1   SDA=17  SCL=16   0x28
 *    S6  Right Foot   SoftWire SDA=9  SCL=10   0x28
 *
 *  UART → ESP32-C3 : Serial1  TX1=Pin1  RX1=Pin0  @ 460800 baud
 *  USB debug        : Serial                        @ 115200 baud
 *
 *  Required Libraries (install via Arduino Library Manager):
 *    - Adafruit BNO055
 *    - Adafruit Unified Sensor
 *    - SoftWire  (by Steve Marple)
 *    - AsyncDelay (dependency of SoftWire)
 *
 *  Serial Commands (send from USB Serial Monitor or Python UI):
 *    'c' — Start N-Pose calibration (hold still for 3 sec)
 *    's' — Print sensor status
 *    'r' — Reset / reboot
 * ============================================================
 */

#include <Adafruit_BNO055.h>
#include <Adafruit_Sensor.h>
#include <AsyncDelay.h>
#include <SoftWire.h>
#include <Wire.h>
#include <utility/imumaths.h>

// ─────────────────────────────────────────────────────────────
//  Pin & Bus Configuration
// ─────────────────────────────────────────────────────────────
#define SW_SDA_PIN 9  // SoftWire SDA for S6
#define SW_SCL_PIN 10 // SoftWire SCL for S6

SoftWire swWire(SW_SDA_PIN, SW_SCL_PIN);

// FIX: SoftWire requires static TX/RX buffers on Teensy 4.1.
// Without these, it uses uninitialised stack memory → random ACK
// failures even when wiring is perfect.
static char swTxBuf[32];
static char swRxBuf[32];

// ─────────────────────────────────────────────────────────────
//  BNO055 Register Addresses (for manual SoftWire reads on S6)
// ─────────────────────────────────────────────────────────────
#define BNO055_CHIP_ID_ADDR 0x00
#define BNO055_CHIP_ID_VAL 0xA0
#define BNO055_PAGE_ID_ADDR 0x07 // FIX: must force page 0 before any init
#define BNO055_OPR_MODE_ADDR 0x3D
#define BNO055_PWR_MODE_ADDR 0x3E
#define BNO055_SYS_TRIGGER_ADDR 0x3F
#define BNO055_UNIT_SEL_ADDR 0x3B // FIX: set explicitly to avoid unit mismatch
#define BNO055_OPR_MODE_CONFIG 0x00
#define BNO055_OPR_MODE_NDOF 0x0C
#define BNO055_QUA_DATA_W_LSB 0x20 // 8 bytes: w, x, y, z (LSB/MSB each)
#define BNO055_ACC_DATA_X_LSB 0x08 // 6 bytes: x, y, z
#define BNO055_GYR_DATA_X_LSB 0x14 // 6 bytes: x, y, z

// ─────────────────────────────────────────────────────────────
//  System Constants
// ─────────────────────────────────────────────────────────────
#define NUM_SENSORS 7
#define SAMPLE_HZ 50
#define SAMPLE_MS (1000 / SAMPLE_HZ) // 20 ms
#define DEBUG_EVERY_N 5   // USB Serial prints at 10 Hz (every 5th packet)
#define CALIB_SAMPLES 150 // 3 seconds @ 50 Hz

// I2C clock — 100 kHz is more reliable with multiple BNO055 breakouts
// sharing a bus (each has 4.7kΩ pull-ups; two in parallel = 2.35kΩ,
// which fights 400 kHz and causes reset loops / blinking LEDs).
#define I2C_CLOCK_HZ 100000UL

// BNO055 boot time: datasheet says up to 650ms after power-on.
// Use 800ms to be safe. Missing this is the #1 cause of blinking.
#define BNO055_BOOT_MS 800

// Retry attempts and delays for sensor initialisation
#define BNO055_INIT_RETRIES 3
#define BNO055_RETRY_DELAY 200 // ms between retries

// Gait event thresholds
#define HEEL_ACCEL_THRESH 15.0f // m/s²  — acceleration spike on foot contact
#define TOE_GYRO_THRESH 150.0f  // deg/s — rotation spike on toe-off
#define EVENT_COOLDOWN_MS 250   // Minimum ms between same-foot events

// ─────────────────────────────────────────────────────────────
//  BNO055 Sensor Instances  (S0–S5 via Adafruit library)
// ─────────────────────────────────────────────────────────────
Adafruit_BNO055 bno[6] = {
    Adafruit_BNO055(0, 0x28, &Wire2), // S0  Pelvis
    Adafruit_BNO055(1, 0x28, &Wire),  // S1  Left Thigh
    Adafruit_BNO055(2, 0x29, &Wire1), // S2  Right Thigh
    Adafruit_BNO055(3, 0x29, &Wire),  // S3  Left Calf
    Adafruit_BNO055(4, 0x29, &Wire2), // S4  Right Calf
    Adafruit_BNO055(5, 0x28, &Wire1), // S5  Left Foot
};

// ─────────────────────────────────────────────────────────────
//  Data Structures
// ─────────────────────────────────────────────────────────────
struct SensorData {
  float qw, qx, qy, qz; // Quaternion (fusion output)
  float ax, ay, az;     // Accelerometer  m/s²
  float gx, gy, gz;     // Gyroscope      deg/s
  bool ok;              // True if last read succeeded
};

struct Quaternion {
  float w, x, y, z;
};

SensorData sData[NUM_SENSORS];
bool sensorOK[NUM_SENSORS];

// ─────────────────────────────────────────────────────────────
//  Calibration State
// ─────────────────────────────────────────────────────────────
bool calibrating = false;
bool calibrated = false;
int calibCount = 0;
float calibSumW[NUM_SENSORS];
float calibSumX[NUM_SENSORS];
float calibSumY[NUM_SENSORS];
float calibSumZ[NUM_SENSORS];
Quaternion refQuat[NUM_SENSORS];

// ─────────────────────────────────────────────────────────────
//  Gait Event Timestamps
// ─────────────────────────────────────────────────────────────
unsigned long lastHeelL = 0, lastHeelR = 0;
unsigned long lastToeL = 0, lastToeR = 0;

// ─────────────────────────────────────────────────────────────
//  Loop Timing
// ─────────────────────────────────────────────────────────────
unsigned long lastSampleTime = 0;
unsigned long packetCount = 0;

// ═════════════════════════════════════════════════════════════
//  SoftWire BNO055 Helpers  (used for S6 — Right Foot)
// ═════════════════════════════════════════════════════════════

bool sw_writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  swWire.beginTransmission(addr);
  swWire.write(reg);
  swWire.write(val);
  return (swWire.endTransmission() == 0);
}

bool sw_readBytes(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  swWire.beginTransmission(addr);
  swWire.write(reg);
  if (swWire.endTransmission(false) != 0)
    return false;
  uint8_t received = swWire.requestFrom((int)addr, (int)len);
  if (received < len)
    return false;
  for (uint8_t i = 0; i < len; i++) {
    buf[i] = swWire.read();
  }
  return true;
}

// ─────────────────────────────────────────────────────────────
//  FIXED sw_bno055_init
//  Changes vs v1.0:
//    1. SoftWire buffers/delay/timeout must be set in setup() before calling
//    2. Force PAGE_ID=0 before every register access
//    3. Full reset (0x80) instead of partial (0x20) — matches v5 which works
//    4. Set UNIT_SEL=0x00 explicitly (m/s², deg/s, degrees)
//    5. Longer post-reset poll loop (15 attempts × 50ms = 750ms headroom)
// ─────────────────────────────────────────────────────────────
bool sw_bno055_init(uint8_t addr) {
  for (int attempt = 0; attempt < BNO055_INIT_RETRIES; attempt++) {
    if (attempt > 0) {
      Serial.print(F("[TEENSY] S6 SoftWire retry #"));
      Serial.println(attempt);
      delay(BNO055_RETRY_DELAY);
    }

    // ── Step 1: Verify chip ID ──────────────────────────────
    uint8_t chipId = 0;
    for (int t = 0; t < 10; t++) {
      if (sw_readBytes(addr, BNO055_CHIP_ID_ADDR, &chipId, 1))
        break;
      delay(30);
    }
    if (chipId != BNO055_CHIP_ID_VAL) {
      Serial.print(F("[TEENSY] S6 bad chip ID: 0x"));
      Serial.println(chipId, HEX);
      continue;
    }

    // ── Step 2: Force page 0 ───────────────────────────────
    // FIX: BNO055 can power up on page 1 — registers 0x3D/3E/3F don't
    // exist on page 1, so writes silently go nowhere without this.
    sw_writeReg(addr, BNO055_PAGE_ID_ADDR, 0x00);
    delay(10);

    // ── Step 3: Config mode before reset ──────────────────
    sw_writeReg(addr, BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_CONFIG);
    delay(25);

    // ── Step 4: Full software reset (RST_SYS = bit 7 = 0x80) ─
    // FIX: v1.0 used 0x20 (RST_INT only) — that resets the interrupt
    // controller but NOT the sensor core, so the chip stays in a
    // bad state.  0x80 is a full chip reset, same as v5.
    sw_writeReg(addr, BNO055_SYS_TRIGGER_ADDR, 0x80);
    delay(700); // BNO055 needs up to 650ms after full reset

    // ── Step 5: Confirm alive after reset ─────────────────
    chipId = 0;
    for (int t = 0; t < 15; t++) {
      if (sw_readBytes(addr, BNO055_CHIP_ID_ADDR, &chipId, 1) &&
          chipId == BNO055_CHIP_ID_VAL)
        break;
      delay(50);
    }
    if (chipId != BNO055_CHIP_ID_VAL) {
      Serial.println(F("[TEENSY] S6 did not recover after reset"));
      continue;
    }

    // ── Step 6: Page 0 again (reset clears page register) ─
    sw_writeReg(addr, BNO055_PAGE_ID_ADDR, 0x00);
    delay(10);

    // ── Step 7: Config mode ────────────────────────────────
    sw_writeReg(addr, BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_CONFIG);
    delay(25);

    // ── Step 8: Normal power mode ─────────────────────────
    sw_writeReg(addr, BNO055_PWR_MODE_ADDR, 0x00);
    delay(10);

    // ── Step 9: Clear SYS_TRIGGER (internal oscillator) ───
    // Do NOT set bit 7 (CLK_SEL) — that demands an external crystal.
    sw_writeReg(addr, BNO055_SYS_TRIGGER_ADDR, 0x00);
    delay(10);

    // ── Step 10: Unit selection ────────────────────────────
    // FIX: set explicitly. Default after reset should be 0x00 but
    // an uninitialised BNO055 sometimes retains OTP values.
    // 0x00 = m/s² (accel), deg/s (gyro), degrees (euler), Windows orient
    sw_writeReg(addr, BNO055_UNIT_SEL_ADDR, 0x00);
    delay(10);

    // ── Step 11: NDOF fusion mode ─────────────────────────
    sw_writeReg(addr, BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_NDOF);
    delay(30);

    // ── Step 12: Verify quaternion data readable ───────────
    uint8_t qbuf[8];
    if (sw_readBytes(addr, BNO055_QUA_DATA_W_LSB, qbuf, 8)) {
      Serial.println(F("[TEENSY] S6 SoftWire NDOF OK"));
      return true;
    }

    Serial.println(F("[TEENSY] S6 quaternion read failed after init"));
  }
  return false;
}

// Read quaternion, accelerometer, and gyroscope from BNO055 over SoftWire
bool sw_bno055_read(uint8_t addr, SensorData &d) {
  uint8_t buf[8];

  // --- Quaternion (registers 0x20–0x27, 8 bytes) ---
  if (!sw_readBytes(addr, BNO055_QUA_DATA_W_LSB, buf, 8))
    return false;
  const float QS = 1.0f / 16384.0f;
  d.qw = (int16_t)(buf[1] << 8 | buf[0]) * QS;
  d.qx = (int16_t)(buf[3] << 8 | buf[2]) * QS;
  d.qy = (int16_t)(buf[5] << 8 | buf[4]) * QS;
  d.qz = (int16_t)(buf[7] << 8 | buf[6]) * QS;

  // --- Accelerometer (registers 0x08–0x0D, 6 bytes) ---
  if (!sw_readBytes(addr, BNO055_ACC_DATA_X_LSB, buf, 6))
    return false;
  const float AS = 1.0f / 100.0f; // BNO055 outputs m/s² × 100
  d.ax = (int16_t)(buf[1] << 8 | buf[0]) * AS;
  d.ay = (int16_t)(buf[3] << 8 | buf[2]) * AS;
  d.az = (int16_t)(buf[5] << 8 | buf[4]) * AS;

  // --- Gyroscope (registers 0x14–0x19, 6 bytes) ---
  if (!sw_readBytes(addr, BNO055_GYR_DATA_X_LSB, buf, 6))
    return false;
  const float GS = 1.0f / 16.0f; // BNO055 outputs deg/s × 16
  d.gx = (int16_t)(buf[1] << 8 | buf[0]) * GS;
  d.gy = (int16_t)(buf[3] << 8 | buf[2]) * GS;
  d.gz = (int16_t)(buf[5] << 8 | buf[4]) * GS;

  // Sanity check: quaternion magnitude should be ~1.0
  float mag = d.qw * d.qw + d.qx * d.qx + d.qy * d.qy + d.qz * d.qz;
  return (mag > 0.5f && mag < 1.5f);
}

// ═════════════════════════════════════════════════════════════
//  Hardware Sensor Read  (S0–S5 via Adafruit BNO055)
// ═════════════════════════════════════════════════════════════

bool readHardwareSensor(int idx, SensorData &d) {
  // Quaternion from NDOF fusion
  imu::Quaternion q = bno[idx].getQuat();
  d.qw = (float)q.w();
  d.qx = (float)q.x();
  d.qy = (float)q.y();
  d.qz = (float)q.z();

  // Accelerometer
  sensors_event_t aEvt;
  bno[idx].getEvent(&aEvt, Adafruit_BNO055::VECTOR_ACCELEROMETER);
  d.ax = aEvt.acceleration.x;
  d.ay = aEvt.acceleration.y;
  d.az = aEvt.acceleration.z;

  // Gyroscope
  sensors_event_t gEvt;
  bno[idx].getEvent(&gEvt, Adafruit_BNO055::VECTOR_GYROSCOPE);
  d.gx = gEvt.gyro.x;
  d.gy = gEvt.gyro.y;
  d.gz = gEvt.gyro.z;

  float mag = d.qw * d.qw + d.qx * d.qx + d.qy * d.qy + d.qz * d.qz;
  return (mag > 0.5f && mag < 1.5f);
}

// Fill a SensorData with safe zero values (for offline sensors)
void zeroSensor(SensorData &d) {
  d.qw = 1.0f;
  d.qx = d.qy = d.qz = 0.0f;
  d.ax = d.ay = d.az = 0.0f;
  d.gx = d.gy = d.gz = 0.0f;
  d.ok = false;
}

// ═════════════════════════════════════════════════════════════
//  N-Pose Calibration
// ═════════════════════════════════════════════════════════════

void startCalibration() {
  calibrating = true;
  calibrated = false;
  calibCount = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    calibSumW[i] = calibSumX[i] = calibSumY[i] = calibSumZ[i] = 0.0f;
  }
  Serial.println(
      F("[TEENSY] Calibration started — hold N-Pose for 3 seconds..."));
  Serial1.println(F("{\"evt\":\"CALIB_START\"}"));
}

void updateCalibration() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (sData[i].ok) {
      calibSumW[i] += sData[i].qw;
      calibSumX[i] += sData[i].qx;
      calibSumY[i] += sData[i].qy;
      calibSumZ[i] += sData[i].qz;
    }
  }
  calibCount++;

  if (calibCount >= CALIB_SAMPLES) {
    for (int i = 0; i < NUM_SENSORS; i++) {
      refQuat[i] = {calibSumW[i] / calibCount, calibSumX[i] / calibCount,
                    calibSumY[i] / calibCount, calibSumZ[i] / calibCount};
      float mag =
          sqrtf(refQuat[i].w * refQuat[i].w + refQuat[i].x * refQuat[i].x +
                refQuat[i].y * refQuat[i].y + refQuat[i].z * refQuat[i].z);
      if (mag > 0.001f) {
        refQuat[i].w /= mag;
        refQuat[i].x /= mag;
        refQuat[i].y /= mag;
        refQuat[i].z /= mag;
      }
    }
    calibrating = false;
    calibrated = true;

    Serial.println(F("[TEENSY] Calibration done. Ref quaternions stored."));
    for (int i = 0; i < NUM_SENSORS; i++) {
      Serial.print(F("[TEENSY] Ref S"));
      Serial.print(i);
      Serial.print(F(": w="));
      Serial.print(refQuat[i].w, 4);
      Serial.print(F(" x="));
      Serial.print(refQuat[i].x, 4);
      Serial.print(F(" y="));
      Serial.print(refQuat[i].y, 4);
      Serial.print(F(" z="));
      Serial.println(refQuat[i].z, 4);
    }
    Serial1.println(F("{\"evt\":\"CALIB_DONE\"}"));
  }
}

// ═════════════════════════════════════════════════════════════
//  Gait Event Detection
// ═════════════════════════════════════════════════════════════

void detectGaitEvents() {
  unsigned long now = millis();

  // ── Left Foot (S5) ──
  if (sData[5].ok) {
    float aMag = sqrtf(sData[5].ax * sData[5].ax + sData[5].ay * sData[5].ay +
                       sData[5].az * sData[5].az);
    float gMag = sqrtf(sData[5].gx * sData[5].gx + sData[5].gy * sData[5].gy +
                       sData[5].gz * sData[5].gz);

    if (aMag > HEEL_ACCEL_THRESH && (now - lastHeelL) > EVENT_COOLDOWN_MS) {
      lastHeelL = now;
      Serial.print(F("[TEENSY] Heel Contact: LEFT at t="));
      Serial.println(now);
      Serial1.print(F("{\"evt\":\"HC_L\",\"t\":"));
      Serial1.print(now);
      Serial1.println(F("}"));
    }
    if (gMag > TOE_GYRO_THRESH && (now - lastToeL) > EVENT_COOLDOWN_MS) {
      lastToeL = now;
      Serial.print(F("[TEENSY] Toe Off: LEFT at t="));
      Serial.println(now);
      Serial1.print(F("{\"evt\":\"TO_L\",\"t\":"));
      Serial1.print(now);
      Serial1.println(F("}"));
    }
  }

  // ── Right Foot (S6) ──
  if (sData[6].ok) {
    float aMag = sqrtf(sData[6].ax * sData[6].ax + sData[6].ay * sData[6].ay +
                       sData[6].az * sData[6].az);
    float gMag = sqrtf(sData[6].gx * sData[6].gx + sData[6].gy * sData[6].gy +
                       sData[6].gz * sData[6].gz);

    if (aMag > HEEL_ACCEL_THRESH && (now - lastHeelR) > EVENT_COOLDOWN_MS) {
      lastHeelR = now;
      Serial.print(F("[TEENSY] Heel Contact: RIGHT at t="));
      Serial.println(now);
      Serial1.print(F("{\"evt\":\"HC_R\",\"t\":"));
      Serial1.print(now);
      Serial1.println(F("}"));
    }
    if (gMag > TOE_GYRO_THRESH && (now - lastToeR) > EVENT_COOLDOWN_MS) {
      lastToeR = now;
      Serial.print(F("[TEENSY] Toe Off: RIGHT at t="));
      Serial.println(now);
      Serial1.print(F("{\"evt\":\"TO_R\",\"t\":"));
      Serial1.print(now);
      Serial1.println(F("}"));
    }
  }
}

// ═════════════════════════════════════════════════════════════
//  JSON Packet Output
// ═════════════════════════════════════════════════════════════

static char jsonBuf[1024];

void sendJsonPacket() {
  unsigned long t = millis();

  int pos = 0;
  pos +=
      snprintf(jsonBuf + pos, sizeof(jsonBuf) - pos, "{\"t\":%lu,\"s\":[", t);

  for (int i = 0; i < NUM_SENSORS; i++) {
    SensorData &d = sData[i];
    pos += snprintf(jsonBuf + pos, sizeof(jsonBuf) - pos,
                    "{\"id\":%d,\"q\":[%.5f,%.5f,%.5f,%.5f],"
                    "\"a\":[%.3f,%.3f,%.3f],"
                    "\"g\":[%.2f,%.2f,%.2f]}%s",
                    i, d.qw, d.qx, d.qy, d.qz, d.ax, d.ay, d.az, d.gx, d.gy,
                    d.gz, (i < NUM_SENSORS - 1) ? "," : "");
  }
  pos += snprintf(jsonBuf + pos, sizeof(jsonBuf) - pos, "]}");

  Serial1.println(jsonBuf);
  Serial.println(jsonBuf);

  if (packetCount % DEBUG_EVERY_N == 0) {
    Serial.print(F("[TEENSY] t="));
    Serial.print(t);
    for (int i = 0; i < NUM_SENSORS; i++) {
      SensorData &d = sData[i];
      Serial.print(F(" S"));
      Serial.print(i);
      Serial.print(F(":["));
      Serial.print(F("w="));
      Serial.print(d.qw, 3);
      Serial.print(F(" x="));
      Serial.print(d.qx, 3);
      Serial.print(F(" y="));
      Serial.print(d.qy, 3);
      Serial.print(F(" z="));
      Serial.print(d.qz, 3);
      if (!d.ok)
        Serial.print(F(" ERR"));
      Serial.print(F("]"));
    }
    Serial.println();
  }
}

// ═════════════════════════════════════════════════════════════
//  Serial Command Handler
// ═════════════════════════════════════════════════════════════

void printStatus() {
  Serial.println(F("[TEENSY] ── Sensor Status ──"));
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(F("[TEENSY]   S"));
    Serial.print(i);
    Serial.print(F(" → "));
    Serial.println(sensorOK[i] ? F("OK") : F("ERROR — not responding"));
  }
  Serial.print(F("[TEENSY] Calibrated: "));
  Serial.println(calibrated ? F("YES") : F("NO"));
  Serial.print(F("[TEENSY] Packets sent: "));
  Serial.println(packetCount);
}

void handleCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'c' || c == 'C')
      startCalibration();
    else if (c == 's' || c == 'S')
      printStatus();
    else if (c == 'r' || c == 'R') {
      Serial.println(F("[TEENSY] Rebooting..."));
      delay(100);
      SCB_AIRCR = 0x05FA0004;
    }
  }
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    if (c == 'c' || c == 'C')
      startCalibration();
    if (c == 's' || c == 'S')
      printStatus();
  }
}

// ─────────────────────────────────────────────────────────────
//  BNO055 Hardware Sensor Init with Retry  (S0–S5)
// ─────────────────────────────────────────────────────────────
bool initBNO055WithRetry(int idx) {
  for (int attempt = 0; attempt < BNO055_INIT_RETRIES; attempt++) {
    if (attempt > 0) {
      Serial.print(F("[TEENSY]   Retry #"));
      Serial.println(attempt);
      delay(BNO055_RETRY_DELAY);
    }

    if (bno[idx].begin()) {
      bno[idx].setExtCrystalUse(false);
      delay(50);

      imu::Quaternion q = bno[idx].getQuat();
      float mag = q.w() * q.w() + q.x() * q.x() + q.y() * q.y() + q.z() * q.z();
      if (mag > 0.1f)
        return true;
      delay(100);
    }
  }
  return false;
}

// ─────────────────────────────────────────────────────────────
//  I2C Bus Recovery
// ─────────────────────────────────────────────────────────────
void recoverI2CBus(TwoWire &wire, int sclPin, int sdaPin) {
  wire.end();
  pinMode(sdaPin, INPUT_PULLUP);
  pinMode(sclPin, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(sclPin, HIGH);
    delayMicroseconds(5);
    digitalWrite(sclPin, LOW);
    delayMicroseconds(5);
  }
  pinMode(sdaPin, OUTPUT);
  digitalWrite(sdaPin, LOW);
  delayMicroseconds(5);
  digitalWrite(sclPin, HIGH);
  delayMicroseconds(5);
  digitalWrite(sdaPin, HIGH);
  delayMicroseconds(5);
  wire.begin();
  wire.setClock(I2C_CLOCK_HZ);
  delay(10);
}

// ═════════════════════════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println(F(""));
  Serial.println(F("[TEENSY] ════════════════════════════════════"));
  Serial.println(F("[TEENSY]  Gait Analysis System — Teensy 4.1"));
  Serial.println(F("[TEENSY]      v1.1 — S6 SoftWire Fixed"));
  Serial.println(F("[TEENSY] ════════════════════════════════════"));

  Serial1.begin(460800);
  Serial.println(F("[TEENSY] Serial1 (UART → ESP32) @ 460800 ready"));

  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
  Wire1.begin();
  Wire1.setClock(I2C_CLOCK_HZ);
  Wire2.begin();
  Wire2.setClock(I2C_CLOCK_HZ);
  Serial.print(F("[TEENSY] I2C buses ready @ "));
  Serial.print(I2C_CLOCK_HZ / 1000);
  Serial.println(F(" kHz"));

  // ── FIX: Configure SoftWire BEFORE calling begin() ───────
  // SoftWire on Teensy 4.1 requires static TX/RX buffers.
  // Without these it writes to uninitialised stack memory, causing
  // random I2C ACK failures that look like wiring problems.
  swWire.setTxBuffer(swTxBuf, sizeof(swTxBuf));
  swWire.setRxBuffer(swRxBuf, sizeof(swRxBuf));
  swWire.setDelay_us(5);   // 5µs half-period ≈ 100 kHz bit rate
  swWire.setTimeout(1000); // 1 second timeout before giving up
  swWire.begin();
  Serial.println(F("[TEENSY] SoftWire (SDA=9, SCL=10) ready for S6"));

  Serial.print(F("[TEENSY] Waiting "));
  Serial.print(BNO055_BOOT_MS);
  Serial.println(F("ms for BNO055 power-on boot..."));
  delay(BNO055_BOOT_MS);

  // ── Initialise S0–S5 via Adafruit BNO055 ─────────────────
  for (int i = 0; i < 6; i++) {
    Serial.print(F("[TEENSY] Init S"));
    Serial.print(i);
    Serial.print(F("... "));

    if (initBNO055WithRetry(i)) {
      sensorOK[i] = true;
      Serial.println(F("OK"));
    } else {
      sensorOK[i] = false;
      Serial.println(F("FAILED"));
      Serial.print(F("[TEENSY] ERROR: S"));
      Serial.print(i);
      Serial.println(F(" not responding — check wiring / power"));

      if (i == 0 || i == 4)
        recoverI2CBus(Wire2, 24, 25);
      else if (i == 1 || i == 3)
        recoverI2CBus(Wire, 19, 18);
      else if (i == 2 || i == 5)
        recoverI2CBus(Wire1, 16, 17);
    }
    delay(50);
  }

  // ── Initialise S6 via SoftWire ────────────────────────────
  Serial.print(F("[TEENSY] Init S6 (SoftWire)... "));
  if (sw_bno055_init(0x28)) {
    sensorOK[6] = true;
    Serial.println(F("OK"));
  } else {
    sensorOK[6] = false;
    Serial.println(F("FAILED"));
    Serial.println(F("[TEENSY] ERROR: S6 not responding — check SDA=9 SCL=10"));
  }

  for (int i = 0; i < NUM_SENSORS; i++)
    zeroSensor(sData[i]);

  int okCount = 0;
  for (int i = 0; i < NUM_SENSORS; i++)
    if (sensorOK[i])
      okCount++;

  Serial.println(F("[TEENSY] ────────────────────────────────────"));
  Serial.print(F("[TEENSY] "));
  Serial.print(okCount);
  Serial.print(F("/"));
  Serial.print(NUM_SENSORS);
  Serial.println(F(" sensors online"));

  if (okCount < NUM_SENSORS) {
    Serial.println(F("[TEENSY] *** SENSOR FAILURE — common causes:"));
    Serial.println(
        F("[TEENSY]   1. Power: sensors need 3.3V, ~12mA each (84mA total)"));
    Serial.println(F(
        "[TEENSY]      Use external 3.3V regulator, not Teensy's onboard one"));
    Serial.println(F(
        "[TEENSY]   2. Pull-ups: remove extra pull-up resistors if stacking"));
    Serial.println(
        F("[TEENSY]      breakout boards (they each have 4.7k onboard)"));
    Serial.println(
        F("[TEENSY]   3. Wiring: check SDA/SCL not swapped on any sensor"));
    Serial.println(
        F("[TEENSY]   4. Address: confirm ADR pin is low=0x28, high=0x29"));
  }

  Serial.println(F("[TEENSY] Commands: 'c'=calibrate  's'=status  'r'=reboot"));
  Serial.println(F("[TEENSY] Streaming at 50 Hz..."));
  Serial.println(F("[TEENSY] ────────────────────────────────────"));

  lastSampleTime = millis();
}

// ═════════════════════════════════════════════════════════════
//  MAIN LOOP
// ═════════════════════════════════════════════════════════════

void loop() {
  unsigned long now = millis();

  if (now - lastSampleTime < SAMPLE_MS)
    return;
  lastSampleTime = now;
  packetCount++;

  handleCommands();

  for (int i = 0; i < 6; i++) {
    if (sensorOK[i]) {
      sData[i].ok = readHardwareSensor(i, sData[i]);
      if (!sData[i].ok) {
        Serial.print(F("[TEENSY] ERROR: S"));
        Serial.print(i);
        Serial.println(F(" read failed"));
      }
    } else {
      zeroSensor(sData[i]);
    }
  }

  if (sensorOK[6]) {
    sData[6].ok = sw_bno055_read(0x28, sData[6]);
    if (!sData[6].ok) {
      Serial.println(F("[TEENSY] ERROR: S6 read failed"));
    }
  } else {
    zeroSensor(sData[6]);
  }

  if (calibrating)
    updateCalibration();

  detectGaitEvents();

  sendJsonPacket();
}
