// =====================================================
// EARLY DECLARATIONS FOR ARDUINO PREPROCESSOR
// These must stay above #include lines so Arduino's auto-generated
// function prototypes know NUM_MOTORS, IK_Result, and CrawlLeg.
// =====================================================
#define NUM_MOTORS 12

struct IK_Result {
  int upperCount;
  int lowerCount;
  bool valid;
};

// Leg indexes used only for crawl gait functions
enum CrawlLeg {
  LEG_FR = 0,
  LEG_FL = 1,
  LEG_BL = 2,
  LEG_BR = 3
};

#include <INST.h>
#include <SCS.h>
#include <SCSCL.h>
#include <SCSerial.h>
#include <SCServo.h>
#include <SMS_STS.h>
#include <Arduino.h>
#include <math.h>
#include <SPI.h>
#include <U8g2lib.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>

// Telemetry service is called from faceDelay() so MQTT + IMU continue
// updating while the robot is moving.
void serviceRobotMQTT();
void serviceRobotIMU();


// =====================================================
// ESP32 + FE-URT-1 + 12 x STS3215
// Complete Robot Dog Demo Code (Old Gait + Smooth Trajectory Planning)
// CH1: Forward / Backward Trot
// CH2: Forward / Backward Crawl  (3 legs stable + 1 leg moving)
// CH3: FAST 4-leg Side walk Right / Left (receiver CH3 -> GPIO34)
// CH4: FAST 4-leg Rotate CW / CCW      (receiver CH4 -> GPIO35)
// CH5: Push-up / Back push-up
// CH6 HIGH: Hip sway
// CH6 LOW: Sitting + Heart / Hi gestures
// CH5 HIGH + CH6 HIGH held together: SMALL HOP / JUMP (only when CH1-CH4 are neutral)
// All walking modes first move only hip motors 3,4,9,10 to the stable walking-home angles.
//
// WALKING SPEED:
//   NORMAL / FAST / SPRINT profiles are selectable.
//   Change DEFAULT_SPEED_MODE below, or send N / F / S in Serial Monitor.
//   Crawl intentionally remains a slower stability gait.
//
// JUMP SAFETY:
//   The jump is open-loop. Start with the conservative values in the JUMP TUNING block.
//   Test with the robot supported before increasing extension.
// =====================================================


// =====================================================
// LCD12864 / ST7920 ROBOT FACE DISPLAY
// Display mounted upside down: U8G2_R2
//
// Wiring:
//   ST7920 PSB      -> GND
//   ST7920 E/SCLK   -> ESP32 GPIO18
//   ST7920 RW/SID   -> ESP32 GPIO23
//   ST7920 RS/CS    -> ESP32 GPIO25
//   ST7920 RST      -> ESP32 GPIO26
//   VCC             -> 5V
//   GND             -> GND
// =====================================================

#define LCD_CLK  18
#define LCD_DATA 23
#define LCD_CS   25
#define LCD_RST  26

// Hardware SPI version
U8G2_ST7920_128X64_F_HW_SPI lcd(U8G2_R2, LCD_CS, LCD_RST);

// Face modes
const int FACE_STARTUP    = 0;
const int FACE_HOME       = 1;
const int FACE_WALK_FWD   = 2;
const int FACE_WALK_BACK  = 3;
const int FACE_PUSH_FRONT = 4;
const int FACE_PUSH_BACK  = 5;
const int FACE_SWAY       = 6;
const int FACE_SIT        = 7;
const int FACE_HEART      = 8;
const int FACE_HI         = 9;
const int FACE_SIDE       = 10;
const int FACE_TURN       = 11;
const int FACE_JUMP       = 12;

int activeFace = FACE_STARTUP;
unsigned long lastFaceUpdateMs = 0;
uint8_t faceFrame = 0;
const unsigned long FACE_FRAME_INTERVAL_MS = 420;
bool lcdFaceReady = false;

// =====================================================
// BASIC DRAWING FUNCTIONS
// =====================================================

void drawFaceLabel(const char* label) {
  lcd.setFont(u8g2_font_6x10_tf);
  int labelWidth = lcd.getStrWidth(label);
  lcd.drawStr((128 - labelWidth) / 2, 10, label);
}

void drawHeartIcon(int x, int y) {
  lcd.drawDisc(x - 4, y, 4);
  lcd.drawDisc(x + 4, y, 4);
  lcd.drawTriangle(x - 9, y + 2, x + 9, y + 2, x, y + 14);
}

void drawOpenEye(int x, int y, int size, bool blink) {
  if (blink) {
    lcd.drawLine(x - 8, y, x + 8, y);
    lcd.drawLine(x - 6, y + 1, x + 6, y + 1);
  } else {
    lcd.drawDisc(x, y, size);
    lcd.setDrawColor(0);
    lcd.drawDisc(x + 2, y - 2, 2);
    lcd.setDrawColor(1);
  }
}

void drawSmileMouth(int yOffset) {
  lcd.drawLine(42, 43 + yOffset, 50, 49 + yOffset);
  lcd.drawLine(50, 49 + yOffset, 62, 52 + yOffset);
  lcd.drawLine(62, 52 + yOffset, 76, 49 + yOffset);
  lcd.drawLine(76, 49 + yOffset, 86, 43 + yOffset);
}

void drawStraightMouth(int y) {
  lcd.drawLine(48, y, 80, y);
  lcd.drawLine(48, y + 1, 80, y + 1);
}

void drawWavyMouth(int y) {
  lcd.drawLine(44, y, 52, y - 3);
  lcd.drawLine(52, y - 3, 60, y + 2);
  lcd.drawLine(60, y + 2, 68, y - 3);
  lcd.drawLine(68, y - 3, 76, y + 2);
  lcd.drawLine(76, y + 2, 84, y);
}

// =====================================================
// MAIN FACE DRAWING FUNCTION
// =====================================================

void drawRobotFace() {
  if (!lcdFaceReady) return;

  lcd.clearBuffer();
  lcd.setDrawColor(1);

  bool blink = (faceFrame % 10 == 0);
  int bob = (faceFrame % 2 == 0) ? 0 : 2;

  switch (activeFace) {
    case FACE_STARTUP:
      drawFaceLabel("ROBOT DOG");
      drawOpenEye(48, 30, 5, false);
      drawOpenEye(80, 30, 5, false);
      drawStraightMouth(47);
      lcd.drawStr(47, 62, "READY");
      break;

    case FACE_HOME:
      drawFaceLabel("HOME");
      drawOpenEye(48, 29, 6, blink);
      drawOpenEye(80, 29, 6, blink);
      drawSmileMouth(0);
      break;

    case FACE_WALK_FWD:
      drawFaceLabel("WALK");
      drawOpenEye(46, 28 + bob, 5, false);
      drawOpenEye(82, 28 + bob, 5, false);
      lcd.drawRFrame(43, 43 + bob, 42, 12, 3);
      lcd.drawLine(51, 44 + bob, 51, 54 + bob);
      lcd.drawLine(64, 44 + bob, 64, 54 + bob);
      lcd.drawLine(77, 44 + bob, 77, 54 + bob);
      break;

    case FACE_WALK_BACK:
      drawFaceLabel("BACK WALK");
      drawOpenEye(46, 29 + bob, 5, false);
      drawOpenEye(82, 29 + bob, 5, false);
      lcd.drawTriangle(42, 47 + bob, 52, 42 + bob, 52, 52 + bob);
      lcd.drawTriangle(86, 47 + bob, 76, 42 + bob, 76, 52 + bob);
      drawStraightMouth(56);
      break;

    case FACE_PUSH_FRONT:
      drawFaceLabel("PUSH UP");
      lcd.drawLine(39, 29, 54, 25);
      lcd.drawLine(74, 25, 89, 29);
      drawWavyMouth(48 + bob);
      break;

    case FACE_PUSH_BACK:
      drawFaceLabel("BACK PUSH");
      lcd.drawLine(39, 25, 54, 29);
      lcd.drawLine(74, 29, 89, 25);
      drawWavyMouth(49 + bob);
      break;

    case FACE_SWAY:
      drawFaceLabel("SWAY");
      drawOpenEye(45 + bob, 30, 5, false);
      drawOpenEye(83 - bob, 30, 5, false);
      drawSmileMouth(bob);
      break;

    case FACE_SIT:
      drawFaceLabel("SIT");
      lcd.drawLine(42, 28, 54, 31);
      lcd.drawLine(74, 31, 86, 28);
      drawStraightMouth(48);
      break;

    case FACE_HEART:
      drawFaceLabel("LOVE");
      drawHeartIcon(48, 25);
      drawHeartIcon(80, 25);
      drawSmileMouth(2);
      break;

    case FACE_HI:
      drawFaceLabel("HI");
      drawOpenEye(47, 30, 5, false);
      lcd.drawLine(74, 30, 89, 30);
      lcd.drawLine(80, 20 + bob, 92, 14 + bob);
      lcd.drawLine(92, 14 + bob, 94, 25 + bob);
      drawSmileMouth(0);
      break;

    case FACE_SIDE:
      drawFaceLabel("SIDE WALK");
      drawOpenEye(46, 29 + bob, 5, false);
      drawOpenEye(82, 29 + bob, 5, false);
      lcd.drawLine(42, 48, 86, 48);
      lcd.drawTriangle(38, 48, 46, 43, 46, 53);
      lcd.drawTriangle(90, 48, 82, 43, 82, 53);
      break;

    case FACE_TURN:
      drawFaceLabel("ROTATE");
      drawOpenEye(46, 29, 5, false);
      drawOpenEye(82, 29, 5, false);
      lcd.drawCircle(64, 48, 10);
      lcd.drawTriangle(72, 39, 82, 39, 77, 47);
      break;

    case FACE_JUMP:
      drawFaceLabel("HOP");
      drawOpenEye(46, 27 - bob, 5, false);
      drawOpenEye(82, 27 - bob, 5, false);
      lcd.drawLine(48, 48 - bob, 80, 48 - bob);
      lcd.drawTriangle(58, 57, 64, 51, 70, 57);
      break;
  }

  lcd.sendBuffer();
}

// =====================================================
// FACE CONTROL FUNCTIONS
// =====================================================

void setRobotFace(int newFace) {
  if (activeFace != newFace) {
    activeFace = newFace;
    faceFrame = 0;
    lastFaceUpdateMs = 0;
    drawRobotFace();
  }
}

void updateRobotFace() {
  if (!lcdFaceReady) return;

  unsigned long now = millis();
  if (now - lastFaceUpdateMs >= FACE_FRAME_INTERVAL_MS) {
    lastFaceUpdateMs = now;
    faceFrame++;
    drawRobotFace();
  }
}

// Use this instead of delay() so LCD animation continues during movements.
void faceDelay(unsigned long ms) {
  if (!lcdFaceReady) {
    delay(ms);
    return;
  }

  unsigned long startMs = millis();
  while (millis() - startMs < ms) {
    updateRobotFace();
    serviceRobotMQTT();
    delay(5);
  }
}

void setupLCDFace() {
  SPI.begin(LCD_CLK, -1, LCD_DATA, LCD_CS);
  lcd.setBusClock(1000000);
  lcd.begin();

  lcdFaceReady = true;
  setRobotFace(FACE_STARTUP);
}

// ---------------- UART SETTINGS ----------------
#define SERVO_RX 16
#define SERVO_TX 17
#define SERVO_BAUD 1000000

HardwareSerial ServoSerial(1);
SMS_STS sts;

// =====================================================
// MPU-6050 IMU ADDITION
// Uses the ESP32 I2C bus only; it does not share the FE-URT-1 UART.
//
// Wiring (fixed for this robot code):
//   MPU-6050 VCC -> ESP32 3.3V
//   MPU-6050 GND -> ESP32 GND / robot common GND
//   MPU-6050 SDA -> ESP32 GPIO21
//   MPU-6050 SCL -> ESP32 GPIO19
//   MPU-6050 AD0 -> GND (normally gives address 0x68)
//   MPU-6050 INT -> not required for this version
// I2C runs at 100 kHz with automatic recovery after repeated read failures.
//
// Mounting assumption for meaningful roll/pitch signs:
//   X axis -> robot forward
//   Y axis -> robot left
//   Z axis -> robot up
// If the board is mounted differently, the raw data still works, but the
// axis/sign mapping can be adjusted later without touching the gait code.
// =====================================================

#define IMU_SDA_PIN 21
#define IMU_SCL_PIN 19

const uint8_t MPU6050_ADDR_PRIMARY   = 0x68;
const uint8_t MPU6050_ADDR_SECONDARY = 0x69;

// Read sensor internally at 50 Hz. MQTT publication is slower so network and
// Serial Monitor output do not interfere with motor control.
const unsigned long IMU_READ_INTERVAL_US = 20000UL;  // 50 Hz

// Reliability settings proven in the standalone MPU-6050 test.
// 100 kHz is deliberately used instead of 400 kHz because it is more robust
// with jumper wires / robot wiring and is still much faster than required.
const uint32_t IMU_I2C_CLOCK_HZ = 100000UL;
const unsigned long IMU_RECOVERY_INTERVAL_MS = 1000UL;
const int IMU_MAX_CONSECUTIVE_FAILURES = 5;

uint8_t imuAddress = MPU6050_ADDR_PRIMARY;
bool imuReady = false;
bool imuFilterInitialized = false;
unsigned long lastIMUReadUs = 0;
unsigned long lastIMURecoveryAttemptMs = 0;
int imuConsecutiveReadFailures = 0;
unsigned long imuRecoveryCount = 0;

float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;

struct IMUTelemetry {
  bool valid;
  float axG;
  float ayG;
  float azG;
  float accelMagnitudeG;
  float gxDps;
  float gyDps;
  float gzDps;
  float rollDeg;
  float pitchDeg;
  float yawDeg;          // Relative yaw from gyro integration; it will drift slowly.
  float temperatureC;
  unsigned long updatedMs;
};

IMUTelemetry imuTelemetry = {
  false, 0, 0, 0, 0,
  0, 0, 0,
  0, 0, 0,
  0, 0
};

bool imuDevicePresent(uint8_t address) {
  Wire.beginTransmission(address);
  return (Wire.endTransmission() == 0);
}

bool imuWriteByte(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return (Wire.endTransmission() == 0);
}

bool imuReadBytes(uint8_t startReg, uint8_t* buffer, uint8_t length) {
  Wire.beginTransmission(imuAddress);
  Wire.write(startReg);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t received = Wire.requestFrom(imuAddress, length, true);
  if (received != length) return false;

  for (uint8_t i = 0; i < length; i++) {
    buffer[i] = Wire.read();
  }
  return true;
}

bool readMPU6050Raw(
  int16_t &axRaw, int16_t &ayRaw, int16_t &azRaw,
  int16_t &tempRaw,
  int16_t &gxRaw, int16_t &gyRaw, int16_t &gzRaw
) {
  uint8_t data[14];
  if (!imuReadBytes(0x3B, data, 14)) return false;

  axRaw   = (int16_t)((data[0]  << 8) | data[1]);
  ayRaw   = (int16_t)((data[2]  << 8) | data[3]);
  azRaw   = (int16_t)((data[4]  << 8) | data[5]);
  tempRaw = (int16_t)((data[6]  << 8) | data[7]);
  gxRaw   = (int16_t)((data[8]  << 8) | data[9]);
  gyRaw   = (int16_t)((data[10] << 8) | data[11]);
  gzRaw   = (int16_t)((data[12] << 8) | data[13]);
  return true;
}

void calibrateMPU6050Gyro() {
  // Keep the robot stationary during startup calibration.
  const int calibrationSamples = 300;
  long sumGX = 0;
  long sumGY = 0;
  long sumGZ = 0;
  int goodSamples = 0;

  Serial.println("[IMU] Gyroscope calibration: keep robot still...");

  for (int i = 0; i < calibrationSamples; i++) {
    int16_t axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw;
    if (readMPU6050Raw(axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw)) {
      sumGX += gxRaw;
      sumGY += gyRaw;
      sumGZ += gzRaw;
      goodSamples++;
    }
    delay(3);
  }

  if (goodSamples > 0) {
    gyroBiasX = ((float)sumGX / (float)goodSamples) / 131.0f;
    gyroBiasY = ((float)sumGY / (float)goodSamples) / 131.0f;
    gyroBiasZ = ((float)sumGZ / (float)goodSamples) / 131.0f;
  }

  Serial.print("[IMU] Gyro bias X/Y/Z (deg/s): ");
  Serial.print(gyroBiasX, 3); Serial.print(" / ");
  Serial.print(gyroBiasY, 3); Serial.print(" / ");
  Serial.println(gyroBiasZ, 3);
}

void setupIMUSensor() {
  Serial.println("======================================");
  Serial.println("Initializing MPU-6050 IMU");
  Serial.print("I2C SDA GPIO"); Serial.print(IMU_SDA_PIN);
  Serial.print("  SCL GPIO"); Serial.println(IMU_SCL_PIN);

  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  Wire.setClock(IMU_I2C_CLOCK_HZ);
  delay(50);

  // Automatically accept either common MPU-6050 address.
  if (imuDevicePresent(MPU6050_ADDR_PRIMARY)) {
    imuAddress = MPU6050_ADDR_PRIMARY;
  } else if (imuDevicePresent(MPU6050_ADDR_SECONDARY)) {
    imuAddress = MPU6050_ADDR_SECONDARY;
  } else {
    imuReady = false;
    imuTelemetry.valid = false;
    lastIMURecoveryAttemptMs = 0;
    Serial.println("[IMU] MPU-6050 not detected at 0x68 or 0x69");
    Serial.println("[IMU] Robot control will continue and automatic recovery will retry every 1 s.");
    Serial.println("======================================");
    return;
  }

  // Wake sensor and set conservative ranges suitable for body orientation.
  // 0x6B PWR_MGMT_1 = 0x01 : wake, use X gyro PLL clock
  // 0x19 SMPLRT_DIV = 9    : 100 Hz sensor sample rate from 1 kHz base
  // 0x1A CONFIG = 3        : digital low-pass filtering
  // 0x1B GYRO_CONFIG = 0   : +/-250 deg/s, 131 LSB/(deg/s)
  // 0x1C ACCEL_CONFIG = 0  : +/-2 g, 16384 LSB/g
  bool ok = true;
  ok &= imuWriteByte(0x6B, 0x01);
  delay(100);
  ok &= imuWriteByte(0x19, 0x09);
  ok &= imuWriteByte(0x1A, 0x03);
  ok &= imuWriteByte(0x1B, 0x00);
  ok &= imuWriteByte(0x1C, 0x00);

  if (!ok) {
    imuReady = false;
    imuTelemetry.valid = false;
    lastIMURecoveryAttemptMs = 0;
    Serial.println("[IMU] Configuration failed. Robot control will continue.");
    Serial.println("[IMU] Automatic recovery will retry every 1 s.");
    Serial.println("======================================");
    return;
  }

  uint8_t whoAmI = 0;
  if (imuReadBytes(0x75, &whoAmI, 1)) {
    Serial.print("[IMU] WHO_AM_I = 0x");
    Serial.println(whoAmI, HEX);
  }

  imuReady = true;
  calibrateMPU6050Gyro();

  // Initialize roll and pitch directly from gravity.
  int16_t axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw;
  if (readMPU6050Raw(axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw)) {
    float ax = (float)axRaw / 16384.0f;
    float ay = (float)ayRaw / 16384.0f;
    float az = (float)azRaw / 16384.0f;
    imuTelemetry.rollDeg  = atan2f(ay, az) * 180.0f / M_PI;
    imuTelemetry.pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / M_PI;
    imuTelemetry.yawDeg   = 0.0f;
    imuFilterInitialized = true;
  }

  imuConsecutiveReadFailures = 0;
  lastIMURecoveryAttemptMs = 0;
  lastIMUReadUs = micros();
  Serial.print("[IMU] MPU-6050 ready at I2C address 0x");
  Serial.println(imuAddress, HEX);
  Serial.println("======================================");
}

bool configureMPU6050ForRecovery() {
  // Detect either common MPU-6050 I2C address.
  if (imuDevicePresent(MPU6050_ADDR_PRIMARY)) {
    imuAddress = MPU6050_ADDR_PRIMARY;
  } else if (imuDevicePresent(MPU6050_ADDR_SECONDARY)) {
    imuAddress = MPU6050_ADDR_SECONDARY;
  } else {
    return false;
  }

  // Re-apply the same configuration used during normal startup.
  bool ok = true;
  ok &= imuWriteByte(0x6B, 0x01);  // wake + X gyro PLL clock
  delay(10);
  ok &= imuWriteByte(0x19, 0x09);  // 100 Hz internal sample rate
  ok &= imuWriteByte(0x1A, 0x03);  // DLPF
  ok &= imuWriteByte(0x1B, 0x00);  // gyro +/-250 deg/s
  ok &= imuWriteByte(0x1C, 0x00);  // accel +/-2 g
  if (!ok) return false;

  // Confirm that a complete sensor frame can be read before declaring recovery.
  int16_t axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw;
  return readMPU6050Raw(axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw);
}

void tryRecoverRobotIMU() {
  if (imuReady) return;

  unsigned long nowMs = millis();
  if (nowMs - lastIMURecoveryAttemptMs < IMU_RECOVERY_INTERVAL_MS) return;
  lastIMURecoveryAttemptMs = nowMs;

  Serial.println("[IMU] Attempting automatic I2C / MPU-6050 recovery...");

  // Restart only the I2C peripheral. Motor UART, LCD, RC and MQTT are untouched.
  Wire.end();
  delay(5);
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  Wire.setClock(IMU_I2C_CLOCK_HZ);
  delay(10);

  if (configureMPU6050ForRecovery()) {
    imuReady = true;
    imuTelemetry.valid = false;
    imuFilterInitialized = false;
    imuConsecutiveReadFailures = 0;
    lastIMUReadUs = micros();
    imuRecoveryCount++;

    // IMPORTANT: do not recalibrate gyro bias here because the robot may be moving.
    // The startup calibration remains in use. Roll/pitch are re-initialized from
    // gravity on the next successful sample and relative yaw restarts from zero.
    Serial.print("[IMU] RECOVERED successfully at address 0x");
    Serial.print(imuAddress, HEX);
    Serial.print("  recovery_count=");
    Serial.println(imuRecoveryCount);
  } else {
    Serial.println("[IMU] Recovery failed. Robot continues normally; retrying in 1 s.");
  }
}

void serviceRobotIMU() {
  if (!imuReady) {
    tryRecoverRobotIMU();
    return;
  }

  unsigned long nowUs = micros();
  unsigned long elapsedUs = nowUs - lastIMUReadUs;
  if (elapsedUs < IMU_READ_INTERVAL_US) return;
  lastIMUReadUs = nowUs;

  float dt = (float)elapsedUs / 1000000.0f;
  if (dt <= 0.0f || dt > 0.20f) dt = 0.02f;

  int16_t axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw;
  if (!readMPU6050Raw(axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw)) {
    imuConsecutiveReadFailures++;

    Serial.print("[IMU] Read failure ");
    Serial.print(imuConsecutiveReadFailures);
    Serial.print("/");
    Serial.println(IMU_MAX_CONSECUTIVE_FAILURES);

    // A single I2C glitch does not take the sensor offline. Only mark it offline
    // after several consecutive failures, as validated in the standalone test.
    if (imuConsecutiveReadFailures >= IMU_MAX_CONSECUTIVE_FAILURES) {
      imuReady = false;
      imuTelemetry.valid = false;
      imuFilterInitialized = false;
      lastIMURecoveryAttemptMs = 0;
      Serial.println("[IMU] Too many consecutive read failures. Automatic recovery enabled.");
    }
    return;
  }

  // A successful read clears any transient failure count.
  imuConsecutiveReadFailures = 0;

  float ax = (float)axRaw / 16384.0f;
  float ay = (float)ayRaw / 16384.0f;
  float az = (float)azRaw / 16384.0f;

  float gx = ((float)gxRaw / 131.0f) - gyroBiasX;
  float gy = ((float)gyRaw / 131.0f) - gyroBiasY;
  float gz = ((float)gzRaw / 131.0f) - gyroBiasZ;

  float rollFromAccel  = atan2f(ay, az) * 180.0f / M_PI;
  float pitchFromAccel = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / M_PI;

  if (!imuFilterInitialized) {
    imuTelemetry.rollDeg = rollFromAccel;
    imuTelemetry.pitchDeg = pitchFromAccel;
    imuTelemetry.yawDeg = 0.0f;
    imuFilterInitialized = true;
  } else {
    const float alpha = 0.98f;
    imuTelemetry.rollDeg = alpha * (imuTelemetry.rollDeg + gx * dt)
                         + (1.0f - alpha) * rollFromAccel;
    imuTelemetry.pitchDeg = alpha * (imuTelemetry.pitchDeg + gy * dt)
                          + (1.0f - alpha) * pitchFromAccel;

    // MPU-6050 has no magnetometer: yaw is relative and will slowly drift.
    imuTelemetry.yawDeg += gz * dt;
    if (imuTelemetry.yawDeg > 180.0f) imuTelemetry.yawDeg -= 360.0f;
    if (imuTelemetry.yawDeg < -180.0f) imuTelemetry.yawDeg += 360.0f;
  }

  imuTelemetry.axG = ax;
  imuTelemetry.ayG = ay;
  imuTelemetry.azG = az;
  imuTelemetry.accelMagnitudeG = sqrtf(ax * ax + ay * ay + az * az);
  imuTelemetry.gxDps = gx;
  imuTelemetry.gyDps = gy;
  imuTelemetry.gzDps = gz;
  imuTelemetry.temperatureC = ((float)tempRaw / 340.0f) + 36.53f;
  imuTelemetry.updatedMs = millis();
  imuTelemetry.valid = true;
}

// ---------------- RC RECEIVER ----------------
#define CH1_PIN 32
#define CH2_PIN 33   // crawl forward/backward
#define CH3_PIN 34   // NEW: side walk right/left (input-only pin, ideal for RC signal)
#define CH4_PIN 35   // NEW: rotate CW/CCW (input-only pin, ideal for RC signal)
#define CH5_PIN 27
#define CH6_PIN 14

// ---------------- MOTOR SETTINGS ----------------
int motorID[NUM_MOTORS] = {
  1, 2, 3,
  4, 5, 6,
  7, 8, 9,
  10, 11, 12
};

// =====================================================
// REAL MOTOR MAPPING
// =====================================================

// Front Right
#define FR_LOWER 1
#define FR_UPPER 2
#define FR_HIP   3

// Front Left
#define FL_HIP   10
#define FL_UPPER 11
#define FL_LOWER 12

// Back Left
#define BL_HIP   4
#define BL_UPPER 6
#define BL_LOWER 5

// Back Right
#define BR_HIP   9
#define BR_UPPER 7
#define BR_LOWER 8

// =====================================================
// FIXED HOME POSITION
// =====================================================
// Corrected HOME (motor IDs 1..12):
// {2007, 2333, 2057, 1995, 1865, 2333, 1765, 2133, 2112, 2091, 1800, 2057}
//
// Trot, crawl, push-up and hip-sway are generated relative to homePos[],
// so they automatically use this calibration.  The absolute sit and
// recovery poses below were shifted by the same per-motor HOME correction.

int fixedHomePos[NUM_MOTORS] = {
  1960, 2333, 2043,
  2037, 1850, 2333,
  1765, 2080, 2080,
  2115, 1800, 2057
};

int homePos[NUM_MOTORS];
int currentCmdPos[NUM_MOTORS];

// =====================================================
// MQTT TELEMETRY ADDITION
// ESP32 -> Wi-Fi -> MQTT broker -> dashboard
//
// IMPORTANT:
//   * FE-URT-1 is the communication bridge.
//   * Position, speed, load, voltage, temperature and current are read
//     from each STS3215 through the existing "sts" object.
//   * Only ONE servo is queried per telemetry slot so robot motion remains
//     the priority and the serial bus is not hit with a 12-servo burst.
// =====================================================

// ---------- Wi-Fi / MQTT configuration ----------
// Configure Wi-Fi locally (never commit secrets.h).
#include "secrets.h"

// Free public broker for testing.
// For a final/private system, replace this with your own authenticated broker.
const char* MQTT_BROKER = "broker.hivemq.com";
const uint16_t MQTT_PORT = 1883;

// Topic root. A unique ESP32 hardware ID is appended automatically.
// Final topics look like:
//   seusl/quadruped/<device-id>/motor/1
//   seusl/quadruped/<device-id>/motor/2
//   ...
//   seusl/quadruped/<device-id>/motor/12
//   seusl/quadruped/<device-id>/robot/status
//   seusl/quadruped/<device-id>/imu
//   seusl/quadruped/<device-id>/availability
const char* MQTT_TOPIC_ROOT = "seusl/quadruped";

WiFiClient mqttNetworkClient;
PubSubClient mqttClient(mqttNetworkClient);

char mqttDeviceId[24]  = {0};
char mqttClientId[48]  = {0};
char mqttBaseTopic[96] = {0};

bool mqttTelemetryReady = false;

unsigned long lastWiFiRetryMs       = 0;
unsigned long lastMQTTRetryMs       = 0;
unsigned long lastServoTelemetryMs  = 0;
unsigned long lastRobotStatusMs     = 0;
unsigned long lastIMUPublishMs      = 0;

const unsigned long WIFI_RETRY_INTERVAL_MS      = 5000;
const unsigned long MQTT_RETRY_INTERVAL_MS      = 5000;
const unsigned long SERVO_TELEMETRY_SLOT_MS     = 120;   // one servo every 120 ms
const unsigned long ROBOT_STATUS_INTERVAL_MS    = 1200;
const unsigned long IMU_PUBLISH_INTERVAL_MS     = 200;   // 5 Hz MQTT + Serial output

uint8_t telemetryMotorIndex = 0;

struct ServoTelemetry {
  bool valid;
  int positionRaw;
  float positionDeg;
  int commandRaw;
  int positionErrorRaw;
  int speedRaw;
  int loadRaw;
  float loadPercent;
  int voltageRaw;
  float voltageV;
  int temperatureC;
  int currentRaw;
  float currentA;
  int moving;
  unsigned long updatedMs;
};

ServoTelemetry servoTelemetry[NUM_MOTORS];

// Return a readable operating mode for the dashboard.
const char* getRobotModeName() {
  switch (activeFace) {
    case FACE_STARTUP:    return "STARTUP";
    case FACE_HOME:       return "HOME";
    case FACE_WALK_FWD:   return "WALK_FORWARD";
    case FACE_WALK_BACK:  return "WALK_BACKWARD";
    case FACE_PUSH_FRONT: return "FRONT_PUSHUP";
    case FACE_PUSH_BACK:  return "BACK_PUSHUP";
    case FACE_SWAY:       return "SWAY";
    case FACE_SIT:        return "SIT";
    case FACE_HEART:      return "HEART";
    case FACE_HI:         return "HI";
    case FACE_SIDE:       return "SIDE_WALK";
    case FACE_TURN:       return "ROTATE";
    case FACE_JUMP:       return "JUMP";
    default:              return "UNKNOWN";
  }
}

// To protect locomotion, broker reconnection is only attempted while the
// robot is in HOME/STARTUP. If an already-connected MQTT session exists,
// telemetry continues while the robot moves.
bool mqttReconnectIsSafe() {
  return (activeFace == FACE_HOME || activeFace == FACE_STARTUP);
}

void publishMQTTAvailability(const char* state) {
  if (!mqttClient.connected()) return;

  char topic[128];
  snprintf(topic, sizeof(topic), "%s/availability", mqttBaseTopic);
  mqttClient.publish(topic, state, true);

  // MQTT SERIAL MONITOR ADDITION: show exactly what is published.
  Serial.println("\n========== MQTT PUBLISH ==========");
  Serial.print("Topic   : ");
  Serial.println(topic);
  Serial.print("Payload : ");
  Serial.println(state);
  Serial.println("==================================");
}

bool connectMQTTNonCritical() {
  if (WiFi.status() != WL_CONNECTED) return false;
  if (!mqttReconnectIsSafe()) return false;

  char willTopic[128];
  snprintf(willTopic, sizeof(willTopic), "%s/availability", mqttBaseTopic);

  Serial.print("[MQTT] Connecting to ");
  Serial.print(MQTT_BROKER);
  Serial.print(":");
  Serial.println(MQTT_PORT);

  // Last Will: dashboard can show OFFLINE if the ESP32 disappears unexpectedly.
  bool connected = mqttClient.connect(
    mqttClientId,
    willTopic,
    0,
    true,
    "offline"
  );

  if (connected) {
    Serial.println("[MQTT] Connected");
    publishMQTTAvailability("online");
    return true;
  }

  Serial.print("[MQTT] Connection failed, state=");
  Serial.println(mqttClient.state());
  return false;
}

void maintainMQTTConnection() {
  if (!mqttTelemetryReady) return;

  unsigned long now = millis();

  // Wi-Fi recovery. Do not wait in a blocking loop.
  if (WiFi.status() != WL_CONNECTED) {
    if (mqttClient.connected()) {
      mqttClient.disconnect();
    }

    if (mqttReconnectIsSafe() &&
        (now - lastWiFiRetryMs >= WIFI_RETRY_INTERVAL_MS)) {
      lastWiFiRetryMs = now;
      Serial.println("[WiFi] Reconnect requested...");
      WiFi.reconnect();
    }
    return;
  }

  // Keep an established MQTT session alive.
  if (mqttClient.connected()) {
    mqttClient.loop();
    return;
  }

  // Avoid broker reconnect attempts in the middle of a gait or gesture.
  if (!mqttReconnectIsSafe()) return;

  if (now - lastMQTTRetryMs >= MQTT_RETRY_INTERVAL_MS) {
    lastMQTTRetryMs = now;
    connectMQTTNonCritical();
  }
}

// Read one STS3215 efficiently.
// FeedBack(id) reads the complete feedback block once.
// ReadPos(-1), ReadSpeed(-1), etc. then use that cached block instead of
// sending a separate serial query for every individual measurement.
void readOneServoTelemetry(uint8_t index) {
  if (index >= NUM_MOTORS) return;

  int id = motorID[index];
  ServoTelemetry &t = servoTelemetry[index];

  int feedbackResult = sts.FeedBack(id);
  if (feedbackResult < 0) {
    t.valid = false;
    t.updatedMs = millis();
    return;
  }

  t.positionRaw       = sts.ReadPos(-1);
  t.speedRaw          = sts.ReadSpeed(-1);
  t.loadRaw           = sts.ReadLoad(-1);
  t.voltageRaw        = sts.ReadVoltage(-1);
  t.temperatureC      = sts.ReadTemper(-1);
  t.currentRaw        = sts.ReadCurrent(-1);
  t.moving            = sts.ReadMove(-1);

  t.commandRaw        = currentCmdPos[index];
  t.positionErrorRaw  = t.positionRaw - t.commandRaw;

  // STS3215 conversions:
  // 4096 counts = 360 degrees
  // voltage feedback: 1 count = 0.1 V
  // current feedback: 1 count = 6.5 mA
  // load full scale: 1000 = 100%
  t.positionDeg = ((float)t.positionRaw * 360.0f) / 4096.0f;
  t.voltageV    = (float)t.voltageRaw * 0.1f;
  t.currentA    = fabs((float)t.currentRaw) * 0.0065f;
  t.loadPercent = fabs((float)t.loadRaw) * 0.1f;

  t.valid = true;
  t.updatedMs = millis();
}

void publishOneServoTelemetry(uint8_t index) {
  if (!mqttClient.connected() || index >= NUM_MOTORS) return;

  readOneServoTelemetry(index);

  int id = motorID[index];
  ServoTelemetry &t = servoTelemetry[index];

  char topic[128];
  char payload[384];

  snprintf(topic, sizeof(topic), "%s/motor/%d", mqttBaseTopic, id);

  if (!t.valid) {
    snprintf(
      payload, sizeof(payload),
      "{\"id\":%d,\"online\":0,\"ts_ms\":%lu}",
      id,
      (unsigned long)millis()
    );
  } else {
    snprintf(
      payload, sizeof(payload),
      "{\"id\":%d,\"online\":1,"
      "\"position_raw\":%d,\"position_deg\":%.2f,"
      "\"command_raw\":%d,\"position_error_raw\":%d,"
      "\"speed_raw\":%d,\"load_raw\":%d,\"load_percent\":%.1f,"
      "\"voltage_raw\":%d,\"voltage_v\":%.2f,"
      "\"temperature_c\":%d,\"current_raw\":%d,\"current_a\":%.3f,"
      "\"moving\":%d,\"ts_ms\":%lu}",
      id,
      t.positionRaw, t.positionDeg,
      t.commandRaw, t.positionErrorRaw,
      t.speedRaw, t.loadRaw, t.loadPercent,
      t.voltageRaw, t.voltageV,
      t.temperatureC, t.currentRaw, t.currentA,
      t.moving,
      (unsigned long)t.updatedMs
    );
  }

  mqttClient.publish(topic, payload, false);

  // MQTT SERIAL MONITOR ADDITION: show exactly what is published.
  Serial.println("\n========== MQTT MOTOR PUBLISH ==========");
  Serial.print("Topic   : ");
  Serial.println(topic);
  Serial.print("Payload : ");
  Serial.println(payload);
  Serial.println("========================================");
}

void publishIMUTelemetry() {
  if (!mqttClient.connected()) return;

  char topic[128];
  char payload[640];
  snprintf(topic, sizeof(topic), "%s/imu", mqttBaseTopic);

  unsigned long nowMs = millis();
  unsigned long lastGoodAgeMs = (imuTelemetry.updatedMs > 0)
                              ? (nowMs - imuTelemetry.updatedMs)
                              : 0;

  if (!imuReady || !imuTelemetry.valid) {
    snprintf(
      payload, sizeof(payload),
      "{\"online\":0,\"read_failures\":%d,\"recovery_count\":%lu,"
      "\"last_good_age_ms\":%lu,\"ts_ms\":%lu}",
      imuConsecutiveReadFailures,
      imuRecoveryCount,
      lastGoodAgeMs,
      nowMs
    );
  } else {
    float gyroMagnitudeDps = sqrtf(
      imuTelemetry.gxDps * imuTelemetry.gxDps +
      imuTelemetry.gyDps * imuTelemetry.gyDps +
      imuTelemetry.gzDps * imuTelemetry.gzDps
    );

    snprintf(
      payload, sizeof(payload),
      "{\"online\":1,"
      "\"ax_g\":%.4f,\"ay_g\":%.4f,\"az_g\":%.4f,\"accel_mag_g\":%.4f,"
      "\"gx_dps\":%.3f,\"gy_dps\":%.3f,\"gz_dps\":%.3f,\"gyro_mag_dps\":%.3f,"
      "\"roll_deg\":%.2f,\"pitch_deg\":%.2f,\"yaw_deg\":%.2f,"
      "\"temperature_c\":%.2f,\"read_failures\":%d,\"recovery_count\":%lu,"
      "\"last_good_age_ms\":%lu,\"ts_ms\":%lu}",
      imuTelemetry.axG,
      imuTelemetry.ayG,
      imuTelemetry.azG,
      imuTelemetry.accelMagnitudeG,
      imuTelemetry.gxDps,
      imuTelemetry.gyDps,
      imuTelemetry.gzDps,
      gyroMagnitudeDps,
      imuTelemetry.rollDeg,
      imuTelemetry.pitchDeg,
      imuTelemetry.yawDeg,
      imuTelemetry.temperatureC,
      imuConsecutiveReadFailures,
      imuRecoveryCount,
      lastGoodAgeMs,
      (unsigned long)imuTelemetry.updatedMs
    );
  }

  mqttClient.publish(topic, payload, false);

  // Show the exact IMU MQTT message in Serial Monitor.
  Serial.println("\n========== MQTT IMU PUBLISH ==========");
  Serial.print("Topic   : ");
  Serial.println(topic);
  Serial.print("Payload : ");
  Serial.println(payload);
  Serial.println("======================================");
}

void publishRobotStatus() {
  if (!mqttClient.connected()) return;

  int motorsOnline = 0;
  float voltageSum = 0.0f;
  float voltageMin = 999.0f;
  float voltageMax = 0.0f;
  float totalCurrentA = 0.0f;
  int maxTemperatureC = -100;

  for (int i = 0; i < NUM_MOTORS; i++) {
    if (!servoTelemetry[i].valid) continue;

    motorsOnline++;
    voltageSum += servoTelemetry[i].voltageV;
    totalCurrentA += servoTelemetry[i].currentA;

    if (servoTelemetry[i].voltageV < voltageMin) {
      voltageMin = servoTelemetry[i].voltageV;
    }
    if (servoTelemetry[i].voltageV > voltageMax) {
      voltageMax = servoTelemetry[i].voltageV;
    }
    if (servoTelemetry[i].temperatureC > maxTemperatureC) {
      maxTemperatureC = servoTelemetry[i].temperatureC;
    }
  }

  float voltageAverage = (motorsOnline > 0)
                       ? voltageSum / (float)motorsOnline
                       : 0.0f;

  if (motorsOnline == 0) {
    voltageMin = 0.0f;
    voltageMax = 0.0f;
    maxTemperatureC = 0;
  }

  char topic[128];
  char payload[512];

  snprintf(topic, sizeof(topic), "%s/robot/status", mqttBaseTopic);

  snprintf(
    payload, sizeof(payload),
    "{\"device_id\":\"%s\",\"mode\":\"%s\","
    "\"uptime_ms\":%lu,\"wifi_rssi_dbm\":%d,\"free_heap\":%u,"
    "\"motors_online\":%d,"
    "\"servo_bus_voltage_avg_v\":%.2f,"
    "\"servo_bus_voltage_min_v\":%.2f,"
    "\"servo_bus_voltage_max_v\":%.2f,"
    "\"total_servo_current_a\":%.3f,"
    "\"max_servo_temperature_c\":%d,"
    "\"imu_online\":%d,\"roll_deg\":%.2f,\"pitch_deg\":%.2f,\"yaw_deg\":%.2f,"
    "\"imu_temperature_c\":%.2f,\"imu_read_failures\":%d,\"imu_recovery_count\":%lu}",
    mqttDeviceId,
    getRobotModeName(),
    (unsigned long)millis(),
    WiFi.RSSI(),
    (unsigned int)ESP.getFreeHeap(),
    motorsOnline,
    voltageAverage,
    voltageMin,
    voltageMax,
    totalCurrentA,
    maxTemperatureC,
    (imuReady && imuTelemetry.valid) ? 1 : 0,
    imuTelemetry.rollDeg,
    imuTelemetry.pitchDeg,
    imuTelemetry.yawDeg,
    imuTelemetry.temperatureC,
    imuConsecutiveReadFailures,
    imuRecoveryCount
  );

  mqttClient.publish(topic, payload, false);

  // MQTT SERIAL MONITOR ADDITION: show exactly what is published.
  Serial.println("\n========== MQTT ROBOT STATUS ==========");
  Serial.print("Topic   : ");
  Serial.println(topic);
  Serial.print("Payload : ");
  Serial.println(payload);
  Serial.println("=======================================");
}

void setupMQTTTelemetry() {
  uint64_t chipId = ESP.getEfuseMac();
  uint32_t chipHigh = (uint32_t)(chipId >> 32);
  uint32_t chipLow  = (uint32_t)chipId;

  snprintf(
    mqttDeviceId, sizeof(mqttDeviceId),
    "%04lX%08lX",
    (unsigned long)chipHigh,
    (unsigned long)chipLow
  );

  snprintf(
    mqttClientId, sizeof(mqttClientId),
    "quadruped-%s",
    mqttDeviceId
  );

  snprintf(
    mqttBaseTopic, sizeof(mqttBaseTopic),
    "%s/%s",
    MQTT_TOPIC_ROOT,
    mqttDeviceId
  );

  for (int i = 0; i < NUM_MOTORS; i++) {
    servoTelemetry[i].valid = false;
  }

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setBufferSize(768);
  mqttClient.setKeepAlive(20);
  mqttClient.setSocketTimeout(1);

  mqttTelemetryReady = true;

  Serial.println("======================================");
  Serial.println("MQTT telemetry enabled");
  Serial.print("MQTT base topic: ");
  Serial.println(mqttBaseTopic);
  Serial.println("Subscribe dashboard to:");
  Serial.print("  ");
  Serial.print(mqttBaseTopic);
  Serial.println("/#");
  Serial.println("======================================");

  // Start Wi-Fi asynchronously; robot startup/motion is not blocked waiting for it.
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  // Allow an immediate MQTT attempt once Wi-Fi becomes connected.
  lastWiFiRetryMs = millis();
  lastMQTTRetryMs = millis() - MQTT_RETRY_INTERVAL_MS;
}

void serviceRobotMQTT() {
  // IMU sampling is independent of Wi-Fi/MQTT and continues during movements.
  serviceRobotIMU();

  if (!mqttTelemetryReady) return;

  maintainMQTTConnection();

  if (!mqttClient.connected()) return;

  unsigned long now = millis();

  // Read and publish only one servo per slot.
  if (now - lastServoTelemetryMs >= SERVO_TELEMETRY_SLOT_MS) {
    lastServoTelemetryMs = now;

    publishOneServoTelemetry(telemetryMotorIndex);

    telemetryMotorIndex++;
    if (telemetryMotorIndex >= NUM_MOTORS) {
      telemetryMotorIndex = 0;
    }
  }

  // Publish IMU orientation/motion data independently of the staggered servo reads.
  if (now - lastIMUPublishMs >= IMU_PUBLISH_INTERVAL_MS) {
    lastIMUPublishMs = now;
    publishIMUTelemetry();
  }

  // Robot-level values are calculated from the latest cached servo + IMU readings.
  if (now - lastRobotStatusMs >= ROBOT_STATUS_INTERVAL_MS) {
    lastRobotStatusMs = now;
    publishRobotStatus();
  }

  mqttClient.loop();
}

// =====================================================
// STABLE WALKING HOME
// =====================================================
// User supplied reference:
// {2008,2338,2043, 2037,1862,2330, 1768,2139,2024, 2115,1794,2053}
// ONLY motors 3, 4, 9 and 10 are taken from that reference.
// Every other motor remains at the current normal HOME.
//
// Normal HOME -> stable walking HOME before any walking gait
// Stable walking HOME -> normal HOME when walking stops
int walkingHomePos[NUM_MOTORS] = {
  1970, 2403, 2048, 
  2019, 1909, 2438,
  1759, 2049, 2086,
  2111, 1794, 2100
};

// =====================================================
// SITTING POSES
// =====================================================
// IMPORTANT: These are the exact sitting coordinates from the original
// sitting code.  The robot first moves from the latest HOME to the old
// sitting HOME before using these poses.  Standing reverses the path.

// Old HOME used only as the transition point for sitting/standing
int sittingTransitionHome[NUM_MOTORS] = {
  2000, 2110, 2045,
  2000, 1885, 2120,
  2048, 2075, 2100,
  2100, 2048, 2048
};

// Exact original intermediate sitting pose
int intermediateSitPose[NUM_MOTORS] = {
  2549, 2596, 2076,
  2019, 2513, 2557,
  1526, 1442, 2048,
  2118, 1597, 1516
};

// Exact original final sitting pose
int sittingPose[NUM_MOTORS] = {
  2349, 2567, 2098,
  1985, 1944, 2738,
  1326, 1978, 2095,
  2060, 1309, 1679
};

// Exact original intermediate return pose
int intermediateReturnPose[NUM_MOTORS] = {
  1838, 2604, 2128,
  1955, 2195, 2961,
  1115, 1741, 2081,
  2105, 1645, 2216
};

// =====================================================
// SERVO & MOVEMENT SETTINGS
// =====================================================

// Pose/gesture settings. These are intentionally kept separate from gait speed
// so changing NORMAL/FAST/SPRINT does NOT change the approved sitting sequence.
int moveSpeed = 550;
int moveAcc   = 45;

int moveSteps = 30;
int moveDelay = 20;

const int POSE_EXTRA_STEPS = 10;

// Walking commands use their own servo speed/acceleration.
int gaitServoSpeed = 700;
int gaitServoAcc   = 55;

// Continuous gait command limiter.
// Larger value = servo target can change faster each frame.
int GAIT_MAX_TICKS_PER_FRAME = 55;

int pushOffset = 600;
int supportOffset = 220;
int swayOffset = 220;
int maxOffsetLimit = 420;

// Right/left correction for upper leg pair movement
int rightSign = 1;
int leftSign  = -1;

// =====================================================
// DINGO-BASED TRAJECTORY / IK PARAMETERS
// =====================================================
const float LINK_UPPER_MM = 40.0;
const float LINK_LOWER_MM = 40.0;
const float HOME_FOOT_X_MM = -20.0;
const float HOME_FOOT_Z_MM = -60.0;
const float SERVO_COUNT_PER_DEG = 4096.0 / 360.0;

// These values are loaded from the selected speed profile.
float STEP_LENGTH_MM = 17.0;
float STEP_HEIGHT_MM = 7.5;
float CYCLE_TIME_MS  = 900.0;
int   GAIT_DT_MS     = 12;

// =====================================================
// CRAWL GAIT SETTINGS
// =====================================================
// Crawl deliberately stays slow. It is the stability gait, not the speed gait.
const float CRAWL_STEP_LENGTH_MM = 10.0;
const float CRAWL_STEP_HEIGHT_MM = 12.0;
const int   CRAWL_SWING_STEPS    = 34;
const int   CRAWL_SHIFT_STEPS    = 42;
const int   CRAWL_STEP_DELAY_MS  = 24;
const int   CRAWL_MAX_TICKS_PER_FRAME = 25;

// =====================================================
// 4-LEG SIDE-WALK / ROTATION TUNING
// =====================================================
// All four legs are commanded every gait frame.
// Pair A = Front Right + Back Left
// Pair B = Front Left  + Back Right
// One diagonal pair swings while the other supports/pushes, then they swap.
int   SIDE_HIP_STEP_TICKS = 90;
float SIDE_STEP_HEIGHT_MM = 8.5;
float SIDE_CYCLE_TIME_MS  = 900.0;
int   SIDE_DT_MS          = 12;

float TURN_STEP_LENGTH_MM = 16.0;
float TURN_STEP_HEIGHT_MM = 8.5;
float TURN_CYCLE_TIME_MS  = 900.0;
int   TURN_DT_MS          = 12;

int FAST_4LEG_MAX_TICKS_PER_FRAME = 60;

// =====================================================
// ADJUSTABLE WALKING SPEED PROFILES
// =====================================================
// Change this ONE value if you want a different startup speed:
//   SPEED_NORMAL = safest starting point
//   SPEED_FAST   = recommended normal walking
//   SPEED_SPRINT = experimental; tune only after FAST is stable
enum SpeedMode {
  SPEED_NORMAL = 0,
  SPEED_FAST   = 1,
  SPEED_SPRINT = 2
};

const int DEFAULT_SPEED_MODE = SPEED_FAST;
int activeSpeedMode = DEFAULT_SPEED_MODE;

struct SpeedProfile {
  float trotCycleMs;
  int   trotDtMs;
  float stepLengthMm;
  float stepHeightMm;
  int   gaitMaxTicks;

  float sideCycleMs;
  int   sideDtMs;
  int   sideHipTicks;
  float sideHeightMm;

  float turnCycleMs;
  int   turnDtMs;
  float turnLengthMm;
  float turnHeightMm;

  int   fast4LegMaxTicks;
  int   servoSpeed;
  int   servoAcc;
};

const SpeedProfile SPEED_PROFILES[3] = {
  // NORMAL: stable first test
  {1200.0, 15, 15.0, 8.0, 40,
   1200.0, 15, 85, 9.0,
   1200.0, 15, 14.0, 9.0,
   50, 550, 45},

  // FAST: recommended starting profile
  {900.0, 12, 17.0, 7.5, 55,
   900.0, 12, 90, 8.5,
   900.0, 12, 16.0, 8.5,
   60, 700, 55},

  // SPRINT: experimental
  {720.0, 10, 18.5, 7.0, 70,
   720.0, 10, 95, 8.0,
   720.0, 10, 18.0, 8.0,
   75, 850, 65}
};

// RC is sampled periodically during the fast gaits rather than on every
// servo frame. This avoids pulseIn() slowing a 10-15 ms gait loop.
const unsigned long FAST_GAIT_RC_CHECK_MS = 60;

// =====================================================
// SMALL HOP / JUMP TUNING
// =====================================================
// Trigger: CH5 HIGH + CH6 HIGH together for JUMP_ARM_HOLD_MS,
// while CH1, CH2, CH3 and CH4 are neutral.
//
// IMPORTANT: This is open-loop. The starting values below are deliberately
// conservative. The first goal is a tiny hop / unloading of the feet.
const bool JUMP_ENABLED = true;
const unsigned long JUMP_ARM_HOLD_MS = 450;

// Foot Z is negative downward from the hip in the current IK convention.
// Less negative = crouch; more negative = extend.
float JUMP_CROUCH_Z_MM  = -50.0;
float JUMP_EXTEND_Z_MM  = -68.0;
float JUMP_FLIGHT_Z_MM  = -61.0;
float JUMP_LANDING_Z_MM = -52.0;

// Exact-step motion timing. No POSE_EXTRA_STEPS are added here.
int JUMP_CROUCH_STEPS = 16;
int JUMP_CROUCH_DT_MS = 10;
int JUMP_EXTEND_STEPS = 5;
int JUMP_EXTEND_DT_MS = 4;
int JUMP_EXTEND_HOLD_MS = 35;
int JUMP_FLIGHT_STEPS = 4;
int JUMP_FLIGHT_DT_MS = 5;
int JUMP_FLIGHT_HOLD_MS = 55;
int JUMP_LANDING_STEPS = 8;
int JUMP_LANDING_DT_MS = 6;
int JUMP_RECOVER_STEPS = 18;
int JUMP_RECOVER_DT_MS = 10;

int JUMP_SERVO_SPEED = 850;
int JUMP_SERVO_ACC   = 70;

// =====================================================
// EXACT JUMP-READY POSE
// =====================================================
// Sequence: HOME -> this pose -> pause -> fast synchronized HOME.
int jumpReadyPose[NUM_MOTORS] = {
  2056, 1929, 2046,
  1998, 1974, 1713,
  2397, 1960, 2118,
  2052, 2308, 2092
};

// Smooth preparation into the crouched jump-ready pose.
int JUMP_READY_STEPS   = 35;
int JUMP_READY_DT_MS   = 15;
int JUMP_READY_HOLD_MS = 500;

// Fast synchronized launch back toward normal HOME.
int JUMP_LAUNCH_SPEED    = 850;
int JUMP_LAUNCH_ACC      = 70;
int JUMP_HOME_SETTLE_MS  = 250;

bool jumping = false;
unsigned long jumpComboStartMs = 0;
bool jumpComboLatched = false;

int SIGN_FR_UPPER =  1;
int SIGN_FR_LOWER =  1;
int SIGN_FL_UPPER = -1;
int SIGN_FL_LOWER = -1;
int SIGN_BR_UPPER =  1;
int SIGN_BR_LOWER =  1;
int SIGN_BL_UPPER = -1;
int SIGN_BL_LOWER = -1;

unsigned long lastPrintMs = 0;

float crawlLegX[4] = {
  HOME_FOOT_X_MM, HOME_FOOT_X_MM, HOME_FOOT_X_MM, HOME_FOOT_X_MM
};

// =====================================================
// HELPER FUNCTIONS
// =====================================================

int idToIndex(int id) {
  return id - 1;
}

int limitPosition(int pos) {
  if (pos < 0) return 0;
  if (pos > 4095) return 4095;
  return pos;
}

int limitOffset(int offset) {
  if (offset > maxOffsetLimit) return maxOffsetLimit;
  if (offset < -maxOffsetLimit) return -maxOffsetLimit;
  return offset;
}

float smoothStep01(float t) {
  // Smooth start and smooth stop: 0 -> 1 with low jerk.
  if (t < 0.0) t = 0.0;
  if (t > 1.0) t = 1.0;
  return t * t * (3.0 - 2.0 * t);
}

int approachPosition(int currentPos, int targetPos, int maxDeltaTicks) {
  targetPos = limitPosition(targetPos);
  int diff = targetPos - currentPos;

  if (diff > maxDeltaTicks) return limitPosition(currentPos + maxDeltaTicks);
  if (diff < -maxDeltaTicks) return limitPosition(currentPos - maxDeltaTicks);
  return targetPos;
}

void writeMotorPosition(int id, int targetPos) {
  targetPos = limitPosition(targetPos);
  sts.WritePosEx(id, targetPos, moveSpeed, moveAcc);
}

void writeMotorPositionPlanned(int id, int targetPos, int maxDeltaTicks) {
  // Continuous gait command using the currently selected gait speed profile.
  int index = idToIndex(id);
  int plannedPos = approachPosition(currentCmdPos[index], targetPos, maxDeltaTicks);
  plannedPos = limitPosition(plannedPos);
  sts.WritePosEx(id, plannedPos, gaitServoSpeed, gaitServoAcc);
  currentCmdPos[index] = plannedPos;
}

// Synchronized STS frame write. SMS_STS::SyncWritePosEx sends the selected
// servo targets as one group write so the legs begin a gait frame together.
void syncWritePlannedFrame(const int ids[], const int targets[], int count,
                           int maxDeltaTicks, int servoSpeed, int servoAcc) {
  if (count < 1) return;
  if (count > NUM_MOTORS) count = NUM_MOTORS;

  u8 idBuf[NUM_MOTORS];
  s16 posBuf[NUM_MOTORS];
  u16 speedBuf[NUM_MOTORS];
  u8 accBuf[NUM_MOTORS];

  for (int i = 0; i < count; i++) {
    int id = ids[i];
    int index = idToIndex(id);
    int planned = approachPosition(currentCmdPos[index], targets[i], maxDeltaTicks);
    planned = limitPosition(planned);

    idBuf[i] = (u8)id;
    posBuf[i] = (s16)planned;
    speedBuf[i] = (u16)servoSpeed;
    accBuf[i] = (u8)servoAcc;

    currentCmdPos[index] = planned;
  }

  sts.SyncWritePosEx(idBuf, (u8)count, posBuf, speedBuf, accBuf);
}

void syncWriteExactFrame(const int targetsByIndex[NUM_MOTORS],
                         int servoSpeed, int servoAcc) {
  u8 idBuf[NUM_MOTORS];
  s16 posBuf[NUM_MOTORS];
  u16 speedBuf[NUM_MOTORS];
  u8 accBuf[NUM_MOTORS];

  for (int i = 0; i < NUM_MOTORS; i++) {
    int target = limitPosition(targetsByIndex[i]);
    idBuf[i] = (u8)motorID[i];
    posBuf[i] = (s16)target;
    speedBuf[i] = (u16)servoSpeed;
    accBuf[i] = (u8)servoAcc;
    currentCmdPos[i] = target;
  }

  sts.SyncWritePosEx(idBuf, (u8)NUM_MOTORS, posBuf, speedBuf, accBuf);
}

int readChannelRaw(int pin) {
  return pulseIn(pin, HIGH, 25000);
}

int readChannel(int pin) {
  int value = readChannelRaw(pin);
  if (value < 900 || value > 2100) {
    return 1500;
  }
  return value;
}

void copyPose(int sourcePose[NUM_MOTORS], int targetPose[NUM_MOTORS]) {
  for (int i = 0; i < NUM_MOTORS; i++) {
    targetPose[i] = sourcePose[i];
  }
}

const char* speedModeName(int mode) {
  if (mode == SPEED_NORMAL) return "NORMAL";
  if (mode == SPEED_SPRINT) return "SPRINT";
  return "FAST";
}

void applySpeedMode(int mode) {
  if (mode < SPEED_NORMAL) mode = SPEED_NORMAL;
  if (mode > SPEED_SPRINT) mode = SPEED_SPRINT;

  activeSpeedMode = mode;
  const SpeedProfile &p = SPEED_PROFILES[activeSpeedMode];

  CYCLE_TIME_MS = p.trotCycleMs;
  GAIT_DT_MS = p.trotDtMs;
  STEP_LENGTH_MM = p.stepLengthMm;
  STEP_HEIGHT_MM = p.stepHeightMm;
  GAIT_MAX_TICKS_PER_FRAME = p.gaitMaxTicks;

  SIDE_CYCLE_TIME_MS = p.sideCycleMs;
  SIDE_DT_MS = p.sideDtMs;
  SIDE_HIP_STEP_TICKS = p.sideHipTicks;
  SIDE_STEP_HEIGHT_MM = p.sideHeightMm;

  TURN_CYCLE_TIME_MS = p.turnCycleMs;
  TURN_DT_MS = p.turnDtMs;
  TURN_STEP_LENGTH_MM = p.turnLengthMm;
  TURN_STEP_HEIGHT_MM = p.turnHeightMm;

  FAST_4LEG_MAX_TICKS_PER_FRAME = p.fast4LegMaxTicks;
  gaitServoSpeed = p.servoSpeed;
  gaitServoAcc = p.servoAcc;

  Serial.print("Walking speed mode: ");
  Serial.print(speedModeName(activeSpeedMode));
  Serial.print(" | trot cycle=");
  Serial.print(CYCLE_TIME_MS);
  Serial.print(" ms | stride=");
  Serial.print(STEP_LENGTH_MM);
  Serial.print(" mm | gait servo speed=");
  Serial.println(gaitServoSpeed);
}

void handleSerialSpeedCommand() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'n' || c == 'N') {
      applySpeedMode(SPEED_NORMAL);
    } else if (c == 'f' || c == 'F') {
      applySpeedMode(SPEED_FAST);
    } else if (c == 's' || c == 'S') {
      applySpeedMode(SPEED_SPRINT);
    }
  }
}

// =====================================================
// HOME FUNCTIONS
// =====================================================

void loadFixedHomePositions() {
  Serial.println("Loading fixed HOME positions...");
  for (int i = 0; i < NUM_MOTORS; i++) {
    homePos[i] = fixedHomePos[i];
  }
}

void readCurrentPositions() {
  Serial.println("Reading current motor positions...");
  for (int i = 0; i < NUM_MOTORS; i++) {
    int id = motorID[i];
    int pos = sts.ReadPos(id);

    if (pos < 0 || pos > 4095) {
      pos = homePos[i];
    }
    currentCmdPos[i] = pos;
    faceDelay(15);
  }
}

void moveToHome() {
  int startPose[NUM_MOTORS];
  for (int i = 0; i < NUM_MOTORS; i++) {
    startPose[i] = currentCmdPos[i];
  }

  int totalSteps = moveSteps + POSE_EXTRA_STEPS;

  for (int step = 1; step <= totalSteps; step++) {
    float t = smoothStep01((float)step / (float)totalSteps);

    for (int i = 0; i < NUM_MOTORS; i++) {
      int newPos = startPose[i] + (homePos[i] - startPose[i]) * t;
      newPos = limitPosition(newPos);
      writeMotorPosition(motorID[i], newPos);
      currentCmdPos[i] = newPos;
    }
    faceDelay(moveDelay);
  }

  for (int i = 0; i < NUM_MOTORS; i++) {
    currentCmdPos[i] = homePos[i];
  }
}

// Move only the four hip motors into the widened stable walking stance.
// M3, M4, M9 and M10 are the ONLY motors changed during this preparation.
void moveToWalkingHome() {
  const int walkHipIDs[4] = {FR_HIP, BL_HIP, BR_HIP, FL_HIP};  // 3,4,9,10
  int startPos[4];

  for (int i = 0; i < 4; i++) {
    int idx = idToIndex(walkHipIDs[i]);
    startPos[i] = currentCmdPos[idx];
  }

  int totalSteps = moveSteps + POSE_EXTRA_STEPS;
  for (int step = 1; step <= totalSteps; step++) {
    float t = smoothStep01((float)step / (float)totalSteps);

    for (int i = 0; i < 4; i++) {
      int id = walkHipIDs[i];
      int idx = idToIndex(id);
      int target = walkingHomePos[idx];
      int newPos = startPos[i] + (target - startPos[i]) * t;
      newPos = limitPosition(newPos);
      writeMotorPosition(id, newPos);
      currentCmdPos[idx] = newPos;
    }
    faceDelay(moveDelay);
  }

  for (int i = 0; i < 4; i++) {
    int id = walkHipIDs[i];
    currentCmdPos[idToIndex(id)] = walkingHomePos[idToIndex(id)];
  }
}

// =====================================================
// INVERSE KINEMATICS & TRAJECTORY (TROT)
// =====================================================

IK_Result calculateIK(float x, float z, int homeUpper, int homeLower, int signUpper, int signLower) {
  IK_Result res;
  res.valid = false;

  float d_sq = x*x + z*z;
  float d = sqrt(d_sq);

  if (d > (LINK_UPPER_MM + LINK_LOWER_MM) || d < fabs(LINK_UPPER_MM - LINK_LOWER_MM)) {
    return res; 
  }

  float cos_lower = (d_sq - LINK_UPPER_MM*LINK_UPPER_MM - LINK_LOWER_MM*LINK_LOWER_MM) / (2.0 * LINK_UPPER_MM * LINK_LOWER_MM);
  float alpha_lower = acos(cos_lower); 

  float alpha_1 = atan2(x, -z);
  float cos_alpha2 = (LINK_UPPER_MM*LINK_UPPER_MM + d_sq - LINK_LOWER_MM*LINK_LOWER_MM) / (2.0 * LINK_UPPER_MM * d);
  float alpha_2 = acos(cos_alpha2);
  float alpha_upper = alpha_1 + alpha_2; 

  float d_sq_home = HOME_FOOT_X_MM*HOME_FOOT_X_MM + HOME_FOOT_Z_MM*HOME_FOOT_Z_MM;
  float d_home = sqrt(d_sq_home);
  float cos_lower_home = (d_sq_home - LINK_UPPER_MM*LINK_UPPER_MM - LINK_LOWER_MM*LINK_LOWER_MM) / (2.0 * LINK_UPPER_MM * LINK_LOWER_MM);
  float alpha_lower_home = acos(cos_lower_home);
  float alpha_1_home = atan2(HOME_FOOT_X_MM, -HOME_FOOT_Z_MM);
  float cos_alpha2_home = (LINK_UPPER_MM*LINK_UPPER_MM + d_sq_home - LINK_LOWER_MM*LINK_LOWER_MM) / (2.0 * LINK_UPPER_MM * d_home);
  float alpha_2_home = acos(cos_alpha2_home);
  float alpha_upper_home = alpha_1_home + alpha_2_home;

  float delta_upper_deg = (alpha_upper - alpha_upper_home) * 180.0 / M_PI;
  float delta_lower_deg = (alpha_lower - alpha_lower_home) * 180.0 / M_PI;

  int upperOffsetTicks = round(delta_upper_deg * SERVO_COUNT_PER_DEG);
  int lowerOffsetTicks = round(delta_lower_deg * SERVO_COUNT_PER_DEG);

  res.upperCount = limitPosition(homeUpper + (signUpper * upperOffsetTicks));
  res.lowerCount = limitPosition(homeLower + (signLower * lowerOffsetTicks));
  res.valid = true;
  return res;
}

void getTrajectoryPoint(float phase, float &x, float &z) {
  float halfLength = STEP_LENGTH_MM / 2.0;

  if (phase < 0.5) {
    float t_swing = phase / 0.5; 
    float x_start = halfLength; 
    float x_end   = -halfLength;
    
    x = HOME_FOOT_X_MM + x_start + (x_end - x_start) * t_swing;
    z = HOME_FOOT_Z_MM + STEP_HEIGHT_MM * sin(t_swing * M_PI);
  } else {
    float t_stance = (phase - 0.5) / 0.5;
    float x_start = -halfLength;
    float x_end   = halfLength;
    
    x = HOME_FOOT_X_MM + x_start + (x_end - x_start) * t_stance;
    z = HOME_FOOT_Z_MM;
  }
}

void executeTrajectoryTrot(int walkDirection) {
  setRobotFace(walkDirection > 0 ? FACE_WALK_FWD : FACE_WALK_BACK);
  moveToWalkingHome();

  Serial.print("TROT ");
  Serial.print(walkDirection > 0 ? "FORWARD" : "BACKWARD");
  Serial.print(" | mode=");
  Serial.println(speedModeName(activeSpeedMode));

  unsigned long strideStartMs = millis();
  unsigned long lastRcCheckMs = 0;

  while (true) {
    // pulseIn() can block while waiting for an RC pulse. Do not call it on
    // every 10-15 ms motor frame; sample the controlling channel periodically.
    if (millis() - lastRcCheckMs >= FAST_GAIT_RC_CHECK_MS) {
      int ch1 = readChannel(CH1_PIN);
      lastRcCheckMs = millis();

      if (walkDirection > 0 && ch1 < 1700) break;
      if (walkDirection < 0 && ch1 > 1300) break;
    }

    unsigned long elapsedMs = millis() - strideStartMs;
    float basePhase = fmod((float)elapsedMs / CYCLE_TIME_MS, 1.0f);

    float phase_FR_BL;
    float phase_FL_BR;

    if (walkDirection < 0) {
      phase_FR_BL = basePhase;
      phase_FL_BR = fmod(basePhase + 0.5f, 1.0f);
    } else {
      phase_FR_BL = fmod(1.0f - basePhase, 1.0f);
      phase_FL_BR = fmod(phase_FR_BL + 0.5f, 1.0f);
    }

    float x_FR_BL, z_FR_BL;
    float x_FL_BR, z_FL_BR;

    getTrajectoryPoint(phase_FR_BL, x_FR_BL, z_FR_BL);
    getTrajectoryPoint(phase_FL_BR, x_FL_BR, z_FL_BR);

    IK_Result fr = calculateIK(x_FR_BL, z_FR_BL,
      walkingHomePos[idToIndex(FR_UPPER)], walkingHomePos[idToIndex(FR_LOWER)],
      SIGN_FR_UPPER, SIGN_FR_LOWER);
    IK_Result bl = calculateIK(x_FR_BL, z_FR_BL,
      walkingHomePos[idToIndex(BL_UPPER)], walkingHomePos[idToIndex(BL_LOWER)],
      SIGN_BL_UPPER, SIGN_BL_LOWER);
    IK_Result fl = calculateIK(x_FL_BR, z_FL_BR,
      walkingHomePos[idToIndex(FL_UPPER)], walkingHomePos[idToIndex(FL_LOWER)],
      SIGN_FL_UPPER, SIGN_FL_LOWER);
    IK_Result br = calculateIK(x_FL_BR, z_FL_BR,
      walkingHomePos[idToIndex(BR_UPPER)], walkingHomePos[idToIndex(BR_LOWER)],
      SIGN_BR_UPPER, SIGN_BR_LOWER);

    if (fr.valid && bl.valid && fl.valid && br.valid) {
      // One synchronized 12-servo frame. Hips are actively held at the stable
      // walking-home values while all eight upper/lower joints perform the trot.
      const int gaitIds[NUM_MOTORS] = {
        FR_LOWER, FR_UPPER, FR_HIP,
        BL_HIP, BL_LOWER, BL_UPPER,
        BR_UPPER, BR_LOWER, BR_HIP,
        FL_HIP, FL_UPPER, FL_LOWER
      };

      int gaitTargets[NUM_MOTORS] = {
        fr.lowerCount, fr.upperCount, walkingHomePos[idToIndex(FR_HIP)],
        walkingHomePos[idToIndex(BL_HIP)], bl.lowerCount, bl.upperCount,
        br.upperCount, br.lowerCount, walkingHomePos[idToIndex(BR_HIP)],
        walkingHomePos[idToIndex(FL_HIP)], fl.upperCount, fl.lowerCount
      };

      syncWritePlannedFrame(
        gaitIds, gaitTargets, NUM_MOTORS,
        GAIT_MAX_TICKS_PER_FRAME, gaitServoSpeed, gaitServoAcc
      );
    }

    faceDelay(GAIT_DT_MS);
  }

  moveToHome();
  setRobotFace(FACE_HOME);
}


// =====================================================
// CRAWL GAIT: 3 LEGS STABLE + 1 LEG MOVING
// =====================================================

void getCrawlLegConfig(int leg, int &upperMotor, int &lowerMotor, int &signUpper, int &signLower) {
  if (leg == LEG_FR) {
    upperMotor = FR_UPPER; lowerMotor = FR_LOWER;
    signUpper = SIGN_FR_UPPER; signLower = SIGN_FR_LOWER;
  } else if (leg == LEG_FL) {
    upperMotor = FL_UPPER; lowerMotor = FL_LOWER;
    signUpper = SIGN_FL_UPPER; signLower = SIGN_FL_LOWER;
  } else if (leg == LEG_BL) {
    upperMotor = BL_UPPER; lowerMotor = BL_LOWER;
    signUpper = SIGN_BL_UPPER; signLower = SIGN_BL_LOWER;
  } else { // LEG_BR
    upperMotor = BR_UPPER; lowerMotor = BR_LOWER;
    signUpper = SIGN_BR_UPPER; signLower = SIGN_BR_LOWER;
  }
}

bool commandCrawlLegFoot(int leg, float x, float z, int maxDeltaTicks) {
  int upperMotor, lowerMotor, signUpper, signLower;
  getCrawlLegConfig(leg, upperMotor, lowerMotor, signUpper, signLower);

  IK_Result ik = calculateIK(
    x, z,
    walkingHomePos[idToIndex(upperMotor)],
    walkingHomePos[idToIndex(lowerMotor)],
    signUpper,
    signLower
  );

  if (!ik.valid) return false;

  writeMotorPositionPlanned(upperMotor, ik.upperCount, maxDeltaTicks);
  writeMotorPositionPlanned(lowerMotor, ik.lowerCount, maxDeltaTicks);
  return true;
}

void holdCrawlSupportLegs(int activeLeg) {
  for (int leg = 0; leg < 4; leg++) {
    if (leg == activeLeg) continue;
    commandCrawlLegFoot(leg, crawlLegX[leg], HOME_FOOT_Z_MM, CRAWL_MAX_TICKS_PER_FRAME);
  }
}

bool crawlShouldStop(int walkDirection) {
  int ch1 = readChannel(CH1_PIN);
  int ch2 = readChannel(CH2_PIN);
  int ch3 = readChannel(CH3_PIN);
  int ch4 = readChannel(CH4_PIN);
  int ch5 = readChannel(CH5_PIN);
  int ch6 = readChannel(CH6_PIN);

  // Stop this mode when CH2 is released from the selected direction.
  if (walkDirection > 0 && ch2 < 1700) return true;
  if (walkDirection < 0 && ch2 > 1300) return true;

  // Stop if another movement channel is selected.
  if (ch1 > 1700 || ch1 < 1300) return true;
  if (ch3 > 1700 || ch3 < 1300) return true;
  if (ch4 > 1700 || ch4 < 1300) return true;
  if (ch5 > 1700 || ch5 < 1300) return true;
  if (ch6 > 1700 || ch6 < 1300) return true;

  return false;
}

void moveAllCrawlFeetToX(float targetX, int steps, int stepDelay) {
  float startX[4];
  for (int leg = 0; leg < 4; leg++) {
    startX[leg] = crawlLegX[leg];
  }

  for (int step = 1; step <= steps; step++) {
    float t = smoothStep01((float)step / (float)steps);
    for (int leg = 0; leg < 4; leg++) {
      float x = startX[leg] + (targetX - startX[leg]) * t;
      commandCrawlLegFoot(leg, x, HOME_FOOT_Z_MM, CRAWL_MAX_TICKS_PER_FRAME);
    }
    faceDelay(stepDelay);
  }

  for (int leg = 0; leg < 4; leg++) {
    crawlLegX[leg] = targetX;
  }
}

void prepareCrawlStart(int walkDirection) {
  // Put all feet slightly behind the body direction first.
  // This is a small ground contact shift, not a lifted step.
  float halfStep = CRAWL_STEP_LENGTH_MM / 2.0;
  float startX = HOME_FOOT_X_MM - (walkDirection * halfStep);

  for (int leg = 0; leg < 4; leg++) {
    crawlLegX[leg] = HOME_FOOT_X_MM;
  }

  moveAllCrawlFeetToX(startX, 34, CRAWL_STEP_DELAY_MS);
}

bool crawlSwingOneLeg(int leg, int walkDirection) {
  float halfStep = CRAWL_STEP_LENGTH_MM / 2.0;
  float startX = crawlLegX[leg];
  float endX = HOME_FOOT_X_MM + (walkDirection * halfStep);

  for (int step = 1; step <= CRAWL_SWING_STEPS; step++) {
    if (crawlShouldStop(walkDirection)) return false;

    float t = smoothStep01((float)step / (float)CRAWL_SWING_STEPS);
    float x = startX + (endX - startX) * t;
    float z = HOME_FOOT_Z_MM + CRAWL_STEP_HEIGHT_MM * sin(t * M_PI);

    // Active leg moves in the air.
    commandCrawlLegFoot(leg, x, z, CRAWL_MAX_TICKS_PER_FRAME);

    // Other 3 legs stay on the ground and support the robot.
    holdCrawlSupportLegs(leg);

    faceDelay(CRAWL_STEP_DELAY_MS);
  }

  // Land active leg and remember its new ground position.
  crawlLegX[leg] = endX;
  for (int settle = 0; settle < 8; settle++) {
    if (crawlShouldStop(walkDirection)) return false;
    commandCrawlLegFoot(leg, crawlLegX[leg], HOME_FOOT_Z_MM, CRAWL_MAX_TICKS_PER_FRAME);
    holdCrawlSupportLegs(leg);
    faceDelay(CRAWL_STEP_DELAY_MS);
  }

  return true;
}

bool crawlBodyShift(int walkDirection) {
  // After all 4 feet are placed forward/backward one-by-one,
  // all 4 legs stay on the ground and slowly push the body.
  // This is the part that creates actual crawling movement.
  float halfStep = CRAWL_STEP_LENGTH_MM / 2.0;
  float targetX = HOME_FOOT_X_MM - (walkDirection * halfStep);
  float startX[4];

  for (int leg = 0; leg < 4; leg++) {
    startX[leg] = crawlLegX[leg];
  }

  for (int step = 1; step <= CRAWL_SHIFT_STEPS; step++) {
    if (crawlShouldStop(walkDirection)) return false;

    float t = smoothStep01((float)step / (float)CRAWL_SHIFT_STEPS);
    for (int leg = 0; leg < 4; leg++) {
      float x = startX[leg] + (targetX - startX[leg]) * t;
      commandCrawlLegFoot(leg, x, HOME_FOOT_Z_MM, CRAWL_MAX_TICKS_PER_FRAME);
    }
    faceDelay(CRAWL_STEP_DELAY_MS);
  }

  for (int leg = 0; leg < 4; leg++) {
    crawlLegX[leg] = targetX;
  }

  return true;
}

void executeCrawlWalk(int walkDirection) {
  setRobotFace(walkDirection > 0 ? FACE_WALK_FWD : FACE_WALK_BACK);
  Serial.println(walkDirection > 0 ? "CRAWL WALK FORWARD" : "CRAWL WALK BACKWARD");

  moveToWalkingHome();
  prepareCrawlStart(walkDirection);

  // Stable crawl order: move one leg at a time.
  // Try this order first. If balance is poor, swap to {LEG_FR, LEG_BR, LEG_FL, LEG_BL}.
  int crawlOrder[4] = {LEG_FR, LEG_BL, LEG_FL, LEG_BR};

  while (!crawlShouldStop(walkDirection)) {
    for (int i = 0; i < 4; i++) {
      if (!crawlSwingOneLeg(crawlOrder[i], walkDirection)) {
        moveToHome();
        setRobotFace(FACE_HOME);
        return;
      }
      faceDelay(60);
    }

    if (!crawlBodyShift(walkDirection)) {
      moveToHome();
      setRobotFace(FACE_HOME);
      return;
    }
    faceDelay(80);
  }

  moveToHome();
  setRobotFace(FACE_HOME);
}

// =====================================================
// FAST 4-LEG SIDE WALK GAIT
// =====================================================

// Side direction: +1 = right, -1 = left.
// Each leg goes through a complete swing + stance cycle.
// During swing the foot is lifted while its hip sweeps laterally.
// During stance the foot stays down and pushes the body sideways.
void getSideTrajectory(float phase, int sideDirection, int hipBase, int &hipTarget, float &z) {
  float halfTicks = SIDE_HIP_STEP_TICKS / 2.0;
  float lateralTicks;

  if (phase < 0.5f) {
    float t = smoothStep01(phase / 0.5f);
    lateralTicks = -halfTicks + (2.0f * halfTicks * t);
    z = HOME_FOOT_Z_MM + SIDE_STEP_HEIGHT_MM * sin(t * M_PI);
  } else {
    float t = smoothStep01((phase - 0.5f) / 0.5f);
    lateralTicks = halfTicks - (2.0f * halfTicks * t);
    z = HOME_FOOT_Z_MM;
  }

  // Mirrored hip installation means the same count sweep is used for all hips.
  // Reverse sideDirection here if the physical robot walks opposite to the stick.
  hipTarget = limitPosition(hipBase - sideDirection * (int)round(lateralTicks));
}


bool getSideLegTargets(int hipMotor, int upperMotor, int lowerMotor,
                       int signUpper, int signLower,
                       float phase, int sideDirection,
                       int &hipTarget, int &upperTarget, int &lowerTarget) {
  float z;
  getSideTrajectory(
    phase,
    sideDirection,
    walkingHomePos[idToIndex(hipMotor)],
    hipTarget,
    z
  );

  IK_Result ik = calculateIK(
    HOME_FOOT_X_MM,
    z,
    walkingHomePos[idToIndex(upperMotor)],
    walkingHomePos[idToIndex(lowerMotor)],
    signUpper,
    signLower
  );

  if (!ik.valid) return false;

  upperTarget = ik.upperCount;
  lowerTarget = ik.lowerCount;
  return true;
}


void executeSideWalk(int sideDirection) {
  setRobotFace(FACE_SIDE);
  Serial.print(sideDirection > 0 ? "4-LEG SIDE WALK RIGHT" : "4-LEG SIDE WALK LEFT");
  Serial.print(" | mode=");
  Serial.println(speedModeName(activeSpeedMode));

  moveToWalkingHome();
  unsigned long strideStartMs = millis();
  unsigned long lastRcCheckMs = 0;

  while (true) {
    if (millis() - lastRcCheckMs >= FAST_GAIT_RC_CHECK_MS) {
      int ch3 = readChannel(CH3_PIN);
      lastRcCheckMs = millis();
      if (sideDirection > 0 && ch3 < 1700) break;
      if (sideDirection < 0 && ch3 > 1300) break;
    }

    unsigned long elapsedMs = millis() - strideStartMs;
    float phaseA = fmod((float)elapsedMs / SIDE_CYCLE_TIME_MS, 1.0f);
    float phaseB = fmod(phaseA + 0.5f, 1.0f);

    int frH, frU, frL;
    int blH, blU, blL;
    int flH, flU, flL;
    int brH, brU, brL;

    bool valid =
      getSideLegTargets(FR_HIP, FR_UPPER, FR_LOWER,
                        SIGN_FR_UPPER, SIGN_FR_LOWER,
                        phaseA, sideDirection, frH, frU, frL) &&
      getSideLegTargets(BL_HIP, BL_UPPER, BL_LOWER,
                        SIGN_BL_UPPER, SIGN_BL_LOWER,
                        phaseA, sideDirection, blH, blU, blL) &&
      getSideLegTargets(FL_HIP, FL_UPPER, FL_LOWER,
                        SIGN_FL_UPPER, SIGN_FL_LOWER,
                        phaseB, sideDirection, flH, flU, flL) &&
      getSideLegTargets(BR_HIP, BR_UPPER, BR_LOWER,
                        SIGN_BR_UPPER, SIGN_BR_LOWER,
                        phaseB, sideDirection, brH, brU, brL);

    if (valid) {
      const int sideIds[NUM_MOTORS] = {
        FR_LOWER, FR_UPPER, FR_HIP,
        BL_HIP, BL_LOWER, BL_UPPER,
        BR_UPPER, BR_LOWER, BR_HIP,
        FL_HIP, FL_UPPER, FL_LOWER
      };
      int sideTargets[NUM_MOTORS] = {
        frL, frU, frH,
        blH, blL, blU,
        brU, brL, brH,
        flH, flU, flL
      };

      syncWritePlannedFrame(
        sideIds, sideTargets, NUM_MOTORS,
        FAST_4LEG_MAX_TICKS_PER_FRAME, gaitServoSpeed, gaitServoAcc
      );
    }

    faceDelay(SIDE_DT_MS);
  }

  moveToHome();
  setRobotFace(FACE_HOME);
}


// =====================================================
// FAST 4-LEG ROTATE / TURN-IN-PLACE GAIT
// =====================================================

// Forward/backward foot trajectory used for turning.
// The right and left sides are driven in opposite travel directions.
void getTurnFootTrajectory(float phase, int direction, float &x, float &z) {
  float halfLength = TURN_STEP_LENGTH_MM / 2.0f;

  if (phase < 0.5f) {
    float t = smoothStep01(phase / 0.5f);
    float localX = halfLength + (-2.0f * halfLength * t);
    x = HOME_FOOT_X_MM + direction * localX;
    z = HOME_FOOT_Z_MM + TURN_STEP_HEIGHT_MM * sin(t * M_PI);
  } else {
    float t = smoothStep01((phase - 0.5f) / 0.5f);
    float localX = -halfLength + (2.0f * halfLength * t);
    x = HOME_FOOT_X_MM + direction * localX;
    z = HOME_FOOT_Z_MM;
  }
}

bool getTurnLegTargets(int hipMotor, int upperMotor, int lowerMotor,
                       int signUpper, int signLower,
                       float phase, int footDirection,
                       int &hipTarget, int &upperTarget, int &lowerTarget) {
  float x, z;
  getTurnFootTrajectory(phase, footDirection, x, z);

  IK_Result ik = calculateIK(
    x,
    z,
    walkingHomePos[idToIndex(upperMotor)],
    walkingHomePos[idToIndex(lowerMotor)],
    signUpper,
    signLower
  );

  if (!ik.valid) return false;

  hipTarget = walkingHomePos[idToIndex(hipMotor)];
  upperTarget = ik.upperCount;
  lowerTarget = ik.lowerCount;
  return true;
}


void executeRotateWalk(int turnDirection) {
  setRobotFace(FACE_TURN);
  Serial.print(turnDirection > 0 ? "4-LEG ROTATE CLOCKWISE" : "4-LEG ROTATE COUNTER-CLOCKWISE");
  Serial.print(" | mode=");
  Serial.println(speedModeName(activeSpeedMode));

  moveToWalkingHome();
  unsigned long strideStartMs = millis();
  unsigned long lastRcCheckMs = 0;

  while (true) {
    if (millis() - lastRcCheckMs >= FAST_GAIT_RC_CHECK_MS) {
      int ch4 = readChannel(CH4_PIN);
      lastRcCheckMs = millis();
      if (turnDirection > 0 && ch4 < 1700) break;
      if (turnDirection < 0 && ch4 > 1300) break;
    }

    unsigned long elapsedMs = millis() - strideStartMs;
    float phaseA = fmod((float)elapsedMs / TURN_CYCLE_TIME_MS, 1.0f);
    float phaseB = fmod(phaseA + 0.5f, 1.0f);

    // Clockwise: right-side feet travel backward while left-side feet travel forward.
    // Counter-clockwise reverses both sides.
    int rightFootDirection = -turnDirection;
    int leftFootDirection  =  turnDirection;

    int frH, frU, frL;
    int blH, blU, blL;
    int flH, flU, flL;
    int brH, brU, brL;

    bool valid =
      getTurnLegTargets(FR_HIP, FR_UPPER, FR_LOWER,
                        SIGN_FR_UPPER, SIGN_FR_LOWER,
                        phaseA, rightFootDirection, frH, frU, frL) &&
      getTurnLegTargets(BL_HIP, BL_UPPER, BL_LOWER,
                        SIGN_BL_UPPER, SIGN_BL_LOWER,
                        phaseA, leftFootDirection, blH, blU, blL) &&
      getTurnLegTargets(FL_HIP, FL_UPPER, FL_LOWER,
                        SIGN_FL_UPPER, SIGN_FL_LOWER,
                        phaseB, leftFootDirection, flH, flU, flL) &&
      getTurnLegTargets(BR_HIP, BR_UPPER, BR_LOWER,
                        SIGN_BR_UPPER, SIGN_BR_LOWER,
                        phaseB, rightFootDirection, brH, brU, brL);

    if (valid) {
      const int turnIds[NUM_MOTORS] = {
        FR_LOWER, FR_UPPER, FR_HIP,
        BL_HIP, BL_LOWER, BL_UPPER,
        BR_UPPER, BR_LOWER, BR_HIP,
        FL_HIP, FL_UPPER, FL_LOWER
      };
      int turnTargets[NUM_MOTORS] = {
        frL, frU, frH,
        blH, blL, blU,
        brU, brL, brH,
        flH, flU, flL
      };

      syncWritePlannedFrame(
        turnIds, turnTargets, NUM_MOTORS,
        FAST_4LEG_MAX_TICKS_PER_FRAME, gaitServoSpeed, gaitServoAcc
      );
    }

    faceDelay(TURN_DT_MS);
  }

  moveToHome();
  setRobotFace(FACE_HOME);
}


// =====================================================
// CUSTOM POSE MOVEMENT
// =====================================================

void moveToCustomPoseSmooth(int targetPose[NUM_MOTORS], int steps, int stepDelay) {
  steps += POSE_EXTRA_STEPS;
  int startPose[NUM_MOTORS];
  for (int i = 0; i < NUM_MOTORS; i++) {
    startPose[i] = currentCmdPos[i];
  }

  for (int step = 1; step <= steps; step++) {
    float t = smoothStep01((float)step / (float)steps);
    for (int i = 0; i < NUM_MOTORS; i++) {
      int newPos = startPose[i] + (targetPose[i] - startPose[i]) * t;
      newPos = limitPosition(newPos);
      writeMotorPosition(motorID[i], newPos);
      currentCmdPos[i] = newPos;
    }
    faceDelay(stepDelay);
  }
  
  for (int i = 0; i < NUM_MOTORS; i++) {
    currentCmdPos[i] = targetPose[i];
  }
}

void holdPose(int targetPose[NUM_MOTORS]) {
  for (int i = 0; i < NUM_MOTORS; i++) {
    writeMotorPosition(motorID[i], targetPose[i]);
    currentCmdPos[i] = targetPose[i];
  }
}

// =====================================================
// RECOVERY SEQUENCES 
// =====================================================

void moveSelectedMotorsToHome(int selectedMotors[], int count, int steps, int stepDelay) {
  steps += POSE_EXTRA_STEPS;
  int startPos[12];
  int targetPos[12];

  for (int i = 0; i < count; i++) {
    int id = selectedMotors[i];
    int index = idToIndex(id);
    startPos[i] = currentCmdPos[index];
    targetPos[i] = homePos[index];
  }

  for (int step = 1; step <= steps; step++) {
    float t = smoothStep01((float)step / (float)steps);
    for (int i = 0; i < count; i++) {
      int id = selectedMotors[i];
      int index = idToIndex(id);
      int newPos = startPos[i] + (targetPos[i] - startPos[i]) * t;
      newPos = limitPosition(newPos);
      writeMotorPosition(id, newPos);
      currentCmdPos[index] = newPos;
    }
    faceDelay(stepDelay);
  }

  for (int i = 0; i < count; i++) {
    int index = idToIndex(selectedMotors[i]);
    currentCmdPos[index] = homePos[index];
  }
}

void moveBack5678ToRecoveryPose(int m5Target, int m6Target, int m7Target, int m8Target, int steps, int stepDelay) {
  steps += POSE_EXTRA_STEPS;
  int ids[4] = {5, 6, 7, 8};
  int targets[4] = {m5Target, m6Target, m7Target, m8Target};
  int starts[4];

  for (int i = 0; i < 4; i++) {
    int index = idToIndex(ids[i]);
    starts[i] = currentCmdPos[index];
    targets[i] = limitPosition(targets[i]);
  }

  for (int step = 1; step <= steps; step++) {
    float t = smoothStep01((float)step / (float)steps);
    for (int i = 0; i < 4; i++) {
      int id = ids[i];
      int index = idToIndex(id);
      int newPos = starts[i] + (targets[i] - starts[i]) * t;
      newPos = limitPosition(newPos);
      writeMotorPosition(id, newPos);
      currentCmdPos[index] = newPos;
    }
    faceDelay(stepDelay);
  }

  for (int i = 0; i < 4; i++) {
    currentCmdPos[idToIndex(ids[i])] = targets[i];
  }
}

void back5678RecoverySequence() {
  // Recalibrated for the latest HOME positions of motors 5-8.
  moveBack5678ToRecoveryPose(2120, 3144,  839, 1838, 28, 16);
  moveBack5678ToRecoveryPose(2270, 2946, 1039, 1688, 28, 16);
  moveBack5678ToRecoveryPose(2350, 2733, 1252, 1608, 28, 16);
  moveBack5678ToRecoveryPose(2270, 2633, 1352, 1688, 28, 16);
  moveBack5678ToRecoveryPose(2140, 2533, 1452, 1742, 28, 16);
}

// =====================================================
// UPPER LEG & PUSH-UP FUNCTIONS
// =====================================================

int getRightUpperTarget(int rightMotor, int offset) {
  int idx = idToIndex(rightMotor);
  return limitPosition(homePos[idx] + rightSign * limitOffset(offset));
}

int getLeftUpperTarget(int leftMotor, int offset) {
  int idx = idToIndex(leftMotor);
  return limitPosition(homePos[idx] + leftSign * limitOffset(offset));
}

void moveUpperPairFromHome(int rightUpperMotor, int leftUpperMotor, int offset) {
  offset = limitOffset(offset);
  int rightIndex = idToIndex(rightUpperMotor);
  int leftIndex  = idToIndex(leftUpperMotor);

  int rightTarget = getRightUpperTarget(rightUpperMotor, offset);
  int leftTarget  = getLeftUpperTarget(leftUpperMotor, offset);

  int rightStart = currentCmdPos[rightIndex];
  int leftStart  = currentCmdPos[leftIndex];

  int totalSteps = moveSteps + POSE_EXTRA_STEPS;

  for (int step = 1; step <= totalSteps; step++) {
    float t = smoothStep01((float)step / (float)totalSteps);
    int rightNew = limitPosition(rightStart + (rightTarget - rightStart) * t);
    int leftNew  = limitPosition(leftStart  + (leftTarget  - leftStart)  * t);

    writeMotorPosition(rightUpperMotor, rightNew);
    writeMotorPosition(leftUpperMotor, leftNew);

    currentCmdPos[rightIndex] = rightNew;
    currentCmdPos[leftIndex]  = leftNew;
    faceDelay(moveDelay);
  }
}

void moveActivePairWithSupport(int activeRight, int activeLeft, int activeOffset, int supportRight, int supportLeft, int supportFixedOffset) {
  int activeRightIndex = idToIndex(activeRight);
  int activeLeftIndex  = idToIndex(activeLeft);
  int supportRightIndex = idToIndex(supportRight);
  int supportLeftIndex  = idToIndex(supportLeft);

  int activeRightTarget = getRightUpperTarget(activeRight, activeOffset);
  int activeLeftTarget  = getLeftUpperTarget(activeLeft, activeOffset);
  int supportRightTarget = getRightUpperTarget(supportRight, supportFixedOffset);
  int supportLeftTarget  = getLeftUpperTarget(supportLeft, supportFixedOffset);

  int activeRightStart = currentCmdPos[activeRightIndex];
  int activeLeftStart  = currentCmdPos[activeLeftIndex];
  int supportRightStart = currentCmdPos[supportRightIndex];
  int supportLeftStart  = currentCmdPos[supportLeftIndex];

  int totalSteps = moveSteps + POSE_EXTRA_STEPS;

  for (int step = 1; step <= totalSteps; step++) {
    float t = smoothStep01((float)step / (float)totalSteps);
    int activeRightNew = limitPosition(activeRightStart + (activeRightTarget - activeRightStart) * t);
    int activeLeftNew  = limitPosition(activeLeftStart  + (activeLeftTarget  - activeLeftStart)  * t);
    int supportRightNew = limitPosition(supportRightStart + (supportRightTarget - supportRightStart) * t);
    int supportLeftNew  = limitPosition(supportLeftStart  + (supportLeftTarget  - supportLeftStart)  * t);

    writeMotorPosition(activeRight, activeRightNew);
    writeMotorPosition(activeLeft, activeLeftNew);
    writeMotorPosition(supportRight, supportRightNew);
    writeMotorPosition(supportLeft, supportLeftNew);

    currentCmdPos[activeRightIndex] = activeRightNew;
    currentCmdPos[activeLeftIndex]  = activeLeftNew;
    currentCmdPos[supportRightIndex] = supportRightNew;
    currentCmdPos[supportLeftIndex]  = supportLeftNew;
    faceDelay(moveDelay);
  }
}

void frontPushUpCycle() {
  setRobotFace(FACE_PUSH_FRONT);
  int backLowerOffset = supportOffset;
  moveUpperPairFromHome(BR_UPPER, BL_UPPER, backLowerOffset);

  while (readChannel(CH5_PIN) > 1700) {
    moveActivePairWithSupport(FR_UPPER, FL_UPPER, pushOffset, BR_UPPER, BL_UPPER, backLowerOffset);
    moveActivePairWithSupport(FR_UPPER, FL_UPPER, -pushOffset, BR_UPPER, BL_UPPER, backLowerOffset);
  }
  moveToHome();
  setRobotFace(FACE_HOME);
}

void backPushUpCycle() {
  setRobotFace(FACE_PUSH_BACK);
  int frontLowerOffset = -supportOffset;
  moveUpperPairFromHome(FR_UPPER, FL_UPPER, frontLowerOffset);

  while (readChannel(CH5_PIN) < 1300) {
    moveActivePairWithSupport(BR_UPPER, BL_UPPER, pushOffset, FR_UPPER, FL_UPPER, frontLowerOffset);
    moveActivePairWithSupport(BR_UPPER, BL_UPPER, -pushOffset, FR_UPPER, FL_UPPER, frontLowerOffset);
  }
  moveToHome();
  setRobotFace(FACE_HOME);
}

// =====================================================
// HIP SWAY FUNCTION
// =====================================================

void moveFourHipsFromHome(int motorA, int offsetA, int motorB, int offsetB, int motorC, int offsetC, int motorD, int offsetD) {
  offsetA = limitOffset(offsetA); offsetB = limitOffset(offsetB);
  offsetC = limitOffset(offsetC); offsetD = limitOffset(offsetD);

  int indexA = idToIndex(motorA); int indexB = idToIndex(motorB);
  int indexC = idToIndex(motorC); int indexD = idToIndex(motorD);

  int startA = currentCmdPos[indexA]; int startB = currentCmdPos[indexB];
  int startC = currentCmdPos[indexC]; int startD = currentCmdPos[indexD];

  int targetA = limitPosition(homePos[indexA] + offsetA);
  int targetB = limitPosition(homePos[indexB] + offsetB);
  int targetC = limitPosition(homePos[indexC] + offsetC);
  int targetD = limitPosition(homePos[indexD] + offsetD);

  int totalSteps = moveSteps + POSE_EXTRA_STEPS;

  for (int step = 1; step <= totalSteps; step++) {
    float t = smoothStep01((float)step / (float)totalSteps);

    int newA = limitPosition(startA + (targetA - startA) * t);
    int newB = limitPosition(startB + (targetB - startB) * t);
    int newC = limitPosition(startC + (targetC - startC) * t);
    int newD = limitPosition(startD + (targetD - startD) * t);

    writeMotorPosition(motorA, newA); writeMotorPosition(motorB, newB);
    writeMotorPosition(motorC, newC); writeMotorPosition(motorD, newD);

    currentCmdPos[indexA] = newA; currentCmdPos[indexB] = newB;
    currentCmdPos[indexC] = newC; currentCmdPos[indexD] = newD;
    faceDelay(moveDelay);
  }
}

void hipSwayCycle() {
  setRobotFace(FACE_SWAY);
  while (readChannel(CH6_PIN) > 1700) {
    moveFourHipsFromHome(FR_HIP, swayOffset, BL_HIP, -swayOffset, FL_HIP, swayOffset, BR_HIP, -swayOffset);
    faceDelay(300);
    moveToHome();
    faceDelay(200);

    if (readChannel(CH6_PIN) <= 1700) break;

    moveFourHipsFromHome(FR_HIP, -swayOffset, BL_HIP, swayOffset, FL_HIP, -swayOffset, BR_HIP, swayOffset);
    faceDelay(300);
    moveToHome();
    faceDelay(200);
  }
  moveToHome();
  setRobotFace(FACE_HOME);
}

// =====================================================
// SITTING GESTURES
// =====================================================

void sittingHeartGesture() {
  setRobotFace(FACE_HEART);
  int heartOpen[NUM_MOTORS];
  int heartClose[NUM_MOTORS];

  copyPose(sittingPose, heartOpen);
  copyPose(sittingPose, heartClose);

  heartOpen[idToIndex(FR_HIP)]   = sittingPose[idToIndex(FR_HIP)] + 120;
  heartOpen[idToIndex(FR_UPPER)] = sittingPose[idToIndex(FR_UPPER)] - 180;
  heartOpen[idToIndex(FR_LOWER)] = sittingPose[idToIndex(FR_LOWER)] + 120;

  heartOpen[idToIndex(FL_HIP)]   = sittingPose[idToIndex(FL_HIP)] - 120;
  heartOpen[idToIndex(FL_UPPER)] = sittingPose[idToIndex(FL_UPPER)] + 180;
  heartOpen[idToIndex(FL_LOWER)] = sittingPose[idToIndex(FL_LOWER)] - 120;

  heartClose[idToIndex(FR_HIP)]   = sittingPose[idToIndex(FR_HIP)] - 120;
  heartClose[idToIndex(FR_UPPER)] = sittingPose[idToIndex(FR_UPPER)] - 260;
  heartClose[idToIndex(FR_LOWER)] = sittingPose[idToIndex(FR_LOWER)] + 220;

  heartClose[idToIndex(FL_HIP)]   = sittingPose[idToIndex(FL_HIP)] + 120;
  heartClose[idToIndex(FL_UPPER)] = sittingPose[idToIndex(FL_UPPER)] + 260;
  heartClose[idToIndex(FL_LOWER)] = sittingPose[idToIndex(FL_LOWER)] - 220;

  moveToCustomPoseSmooth(heartOpen, 25, 12);
  faceDelay(150);
  moveToCustomPoseSmooth(heartClose, 25, 12);
  faceDelay(300);
  moveToCustomPoseSmooth(sittingPose, 25, 12);
  setRobotFace(FACE_SIT);
}

void sittingHiGesture() {
  setRobotFace(FACE_HI);
  int hiUp[NUM_MOTORS];
  int hiLeft[NUM_MOTORS];
  int hiRight[NUM_MOTORS];

  copyPose(sittingPose, hiUp);
  copyPose(sittingPose, hiLeft);
  copyPose(sittingPose, hiRight);

  hiUp[idToIndex(FL_HIP)]   = sittingPose[idToIndex(FL_HIP)] + 180;
  hiUp[idToIndex(FL_UPPER)] = sittingPose[idToIndex(FL_UPPER)] + 280;
  hiUp[idToIndex(FL_LOWER)] = sittingPose[idToIndex(FL_LOWER)] - 220;

  hiLeft[idToIndex(FL_HIP)]   = sittingPose[idToIndex(FL_HIP)] - 120;
  hiLeft[idToIndex(FL_UPPER)] = sittingPose[idToIndex(FL_UPPER)] + 280;
  hiLeft[idToIndex(FL_LOWER)] = sittingPose[idToIndex(FL_LOWER)] - 220;

  hiRight[idToIndex(FL_HIP)]   = sittingPose[idToIndex(FL_HIP)] + 220;
  hiRight[idToIndex(FL_UPPER)] = sittingPose[idToIndex(FL_UPPER)] + 280;
  hiRight[idToIndex(FL_LOWER)] = sittingPose[idToIndex(FL_LOWER)] - 220;

  moveToCustomPoseSmooth(hiUp, 25, 12);
  faceDelay(150);
  moveToCustomPoseSmooth(hiLeft, 18, 10);
  faceDelay(100);
  moveToCustomPoseSmooth(hiRight, 18, 10);
  faceDelay(100);
  moveToCustomPoseSmooth(hiLeft, 18, 10);
  faceDelay(100);
  moveToCustomPoseSmooth(hiRight, 18, 10);
  faceDelay(100);
  moveToCustomPoseSmooth(sittingPose, 25, 12);
  setRobotFace(FACE_SIT);
}

void hipSitSmooth() {
  setRobotFace(FACE_SIT);

  // Latest standing HOME -> old sitting HOME
  moveToCustomPoseSmooth(sittingTransitionHome, 50, 22);
  faceDelay(250);

  // Use the exact original sitting sequence/coordinates
  moveToCustomPoseSmooth(intermediateSitPose, 50, 22);
  faceDelay(250);
  moveToCustomPoseSmooth(sittingPose, 55, 24);

  while (readChannel(CH6_PIN) < 1300) {
    int ch5 = readChannel(CH5_PIN);
    if (ch5 > 1700) {
      sittingHeartGesture();
    } else if (ch5 < 1300) {
      sittingHiGesture();
    } else {
      holdPose(sittingPose);
      faceDelay(100);
    }
  }

  // Reverse the sitting path when standing:
  // sitting -> original return pose -> old sitting HOME -> latest HOME
  moveToCustomPoseSmooth(intermediateReturnPose, 45, 20);
  faceDelay(200);

  moveToCustomPoseSmooth(sittingTransitionHome, 50, 22);
  faceDelay(250);

  moveToHome();
  faceDelay(200);
  setRobotFace(FACE_HOME);
}

// =====================================================
// SMALL HOP / JUMP
// =====================================================

// Build a 12-motor pose from one vertical foot target.
// Hips remain at the widened walking-home values.
bool buildJumpPose(float zMm, int targetPose[NUM_MOTORS]) {
  copyPose(walkingHomePos, targetPose);

  IK_Result fr = calculateIK(HOME_FOOT_X_MM, zMm,
    walkingHomePos[idToIndex(FR_UPPER)], walkingHomePos[idToIndex(FR_LOWER)],
    SIGN_FR_UPPER, SIGN_FR_LOWER);
  IK_Result fl = calculateIK(HOME_FOOT_X_MM, zMm,
    walkingHomePos[idToIndex(FL_UPPER)], walkingHomePos[idToIndex(FL_LOWER)],
    SIGN_FL_UPPER, SIGN_FL_LOWER);
  IK_Result bl = calculateIK(HOME_FOOT_X_MM, zMm,
    walkingHomePos[idToIndex(BL_UPPER)], walkingHomePos[idToIndex(BL_LOWER)],
    SIGN_BL_UPPER, SIGN_BL_LOWER);
  IK_Result br = calculateIK(HOME_FOOT_X_MM, zMm,
    walkingHomePos[idToIndex(BR_UPPER)], walkingHomePos[idToIndex(BR_LOWER)],
    SIGN_BR_UPPER, SIGN_BR_LOWER);

  if (!fr.valid || !fl.valid || !bl.valid || !br.valid) return false;

  targetPose[idToIndex(FR_UPPER)] = fr.upperCount;
  targetPose[idToIndex(FR_LOWER)] = fr.lowerCount;

  targetPose[idToIndex(FL_UPPER)] = fl.upperCount;
  targetPose[idToIndex(FL_LOWER)] = fl.lowerCount;

  targetPose[idToIndex(BL_UPPER)] = bl.upperCount;
  targetPose[idToIndex(BL_LOWER)] = bl.lowerCount;

  targetPose[idToIndex(BR_UPPER)] = br.upperCount;
  targetPose[idToIndex(BR_LOWER)] = br.lowerCount;

  return true;
}

// Exact-step movement for jump phases. Unlike moveToCustomPoseSmooth(), this
// function does not add POSE_EXTRA_STEPS.
void moveJumpPose(int targetPose[NUM_MOTORS], int steps, int stepDelayMs,
                  int servoSpeed, int servoAcc, bool useSmoothCurve) {
  if (steps < 1) steps = 1;

  int startPose[NUM_MOTORS];
  for (int i = 0; i < NUM_MOTORS; i++) {
    startPose[i] = currentCmdPos[i];
  }

  for (int step = 1; step <= steps; step++) {
    float t = (float)step / (float)steps;
    if (useSmoothCurve) t = smoothStep01(t);

    int frameTargets[NUM_MOTORS];
    for (int i = 0; i < NUM_MOTORS; i++) {
      int newPos = startPose[i] + (int)round((targetPose[i] - startPose[i]) * t);
      frameTargets[i] = limitPosition(newPos);
    }

    // True synchronized 12-servo STS frame.
    syncWriteExactFrame(frameTargets, servoSpeed, servoAcc);
    faceDelay(stepDelayMs);
  }
}

bool jumpControlChannelsNeutral(int ch1, int ch2, int ch3, int ch4) {
  const int neutralLow = 1350;
  const int neutralHigh = 1650;
  return (ch1 >= neutralLow && ch1 <= neutralHigh &&
          ch2 >= neutralLow && ch2 <= neutralHigh &&
          ch3 >= neutralLow && ch3 <= neutralHigh &&
          ch4 >= neutralLow && ch4 <= neutralHigh);
}

void performSmallJump() {
  if (!JUMP_ENABLED || jumping) return;

  jumping = true;
  setRobotFace(FACE_JUMP);

  Serial.println("==============================");
  Serial.println("JUMP STARTED");
  Serial.println("==============================");

  // 1) Move smoothly from the current HOME posture into the exact
  //    user-specified jump-ready/crouched pose.
  Serial.println("1. Moving to jump-ready position...");
  moveJumpPose(
    jumpReadyPose,
    JUMP_READY_STEPS, JUMP_READY_DT_MS,
    moveSpeed, moveAcc,
    true
  );

  // 2) Rest briefly in the crouched position.
  Serial.println("2. Jump-ready pose reached");
  faceDelay(JUMP_READY_HOLD_MS);

  // 3) HOP: command all 12 STS3215 servos to normal HOME in one
  //    synchronized group write. This is the explosive extension.
  Serial.println("3. HOP!");
  syncWriteExactFrame(
    homePos,
    JUMP_LAUNCH_SPEED,
    JUMP_LAUNCH_ACC
  );

  // Allow the synchronized extension to complete.
  faceDelay(JUMP_HOME_SETTLE_MS);

  // Keep the software position state exactly aligned with HOME.
  for (int i = 0; i < NUM_MOTORS; i++) {
    currentCmdPos[i] = homePos[i];
  }

  jumping = false;
  setRobotFace(FACE_HOME);

  Serial.println("4. HOME reached");
  Serial.println("JUMP COMPLETE");
  Serial.println("==============================");
}


// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  faceDelay(1000);
  setupLCDFace();

  // Dashboard IMU telemetry (MPU-6050 on SDA=21, SCL=19).
  setupIMUSensor();

  pinMode(CH1_PIN, INPUT);
  pinMode(CH2_PIN, INPUT);
  pinMode(CH3_PIN, INPUT);
  pinMode(CH4_PIN, INPUT);
  pinMode(CH5_PIN, INPUT);
  pinMode(CH6_PIN, INPUT);

  ServoSerial.begin(SERVO_BAUD, SERIAL_8N1, SERVO_RX, SERVO_TX);
  sts.pSerial = &ServoSerial;

  Serial.println("======================================");
  Serial.println("Robot Dog Complete Demo Ready");
  Serial.println("======================================");

  loadFixedHomePositions();
  applySpeedMode(DEFAULT_SPEED_MODE);
  readCurrentPositions();
  moveToHome();
  setRobotFace(FACE_HOME);

  // Start Wi-Fi/MQTT only after the robot is mechanically ready.
  // Connection/reconnection is non-blocking.
  setupMQTTTelemetry();

  Serial.println("HOME set. Ready for RC commands.");
  Serial.println("Serial speed control: N=Normal, F=Fast, S=Sprint");
  Serial.println("Jump: hold CH5 HIGH + CH6 HIGH with CH1-CH4 neutral.");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  updateRobotFace();
  serviceRobotMQTT();
  handleSerialSpeedCommand();

  int ch1Raw = readChannelRaw(CH1_PIN);
  int ch2Raw = readChannelRaw(CH2_PIN);
  int ch3Raw = readChannelRaw(CH3_PIN);
  int ch4Raw = readChannelRaw(CH4_PIN);
  int ch5Raw = readChannelRaw(CH5_PIN);
  int ch6Raw = readChannelRaw(CH6_PIN);

  int ch1 = (ch1Raw >= 900 && ch1Raw <= 2100) ? ch1Raw : 1500;
  int ch2 = (ch2Raw >= 900 && ch2Raw <= 2100) ? ch2Raw : 1500;
  int ch3 = (ch3Raw >= 900 && ch3Raw <= 2100) ? ch3Raw : 1500;
  int ch4 = (ch4Raw >= 900 && ch4Raw <= 2100) ? ch4Raw : 1500;
  int ch5 = (ch5Raw >= 900 && ch5Raw <= 2100) ? ch5Raw : 1500;
  int ch6 = (ch6Raw >= 900 && ch6Raw <= 2100) ? ch6Raw : 1500;

  if (millis() - lastPrintMs > 350) {
    lastPrintMs = millis();
    Serial.print("CH1="); Serial.print(ch1);
    Serial.print("  CH2="); Serial.print(ch2);
    Serial.print("  CH3="); Serial.print(ch3);
    Serial.print("  CH4="); Serial.print(ch4);
    Serial.print("  CH5="); Serial.print(ch5);
    Serial.print("  CH6="); Serial.print(ch6);
    Serial.print("  SPEED="); Serial.println(speedModeName(activeSpeedMode));
  }

  // ===================================================
  // JUMP COMBINATION
  // ===================================================
  // CH5 HIGH + CH6 HIGH must be held for 450 ms.
  // CH1-CH4 must all be neutral. While the combination is being armed,
  // normal CH5/CH6 actions are suppressed.
  bool jumpCombo = (ch5 > 1800 && ch6 > 1800);
  bool jumpNeutral = jumpControlChannelsNeutral(ch1, ch2, ch3, ch4);

  if (jumpCombo) {
    if (!jumpNeutral) {
      jumpComboStartMs = 0;
      setRobotFace(FACE_HOME);
      faceDelay(20);
      return;
    }

    if (!jumpComboLatched) {
      if (jumpComboStartMs == 0) {
        jumpComboStartMs = millis();
        Serial.println("Jump combo detected - hold to arm...");
      }

      if (millis() - jumpComboStartMs >= JUMP_ARM_HOLD_MS) {
        jumpComboLatched = true;
        performSmallJump();
      }
    }

    // Do not allow sway/push-up while the jump combination is held.
    faceDelay(20);
    return;
  } else {
    jumpComboStartMs = 0;
    jumpComboLatched = false;
  }

  // ===================================================
  // MOVEMENT PRIORITY
  // ===================================================
  // CH2 = crawl
  // CH3 = 4-leg side walk
  // CH4 = 4-leg rotation
  // CH1 = diagonal trot forward/backward
  // CH5/CH6 keep the approved push-up/sway/sitting functions.
  if (ch2 > 1700) {
    executeCrawlWalk(1);
  }
  else if (ch2 < 1300) {
    executeCrawlWalk(-1);
  }
  else if (ch3 > 1700) {
    executeSideWalk(1);
  }
  else if (ch3 < 1300) {
    executeSideWalk(-1);
  }
  else if (ch4 > 1700) {
    executeRotateWalk(1);
  }
  else if (ch4 < 1300) {
    executeRotateWalk(-1);
  }
  else if (ch1 > 1700) {
    executeTrajectoryTrot(1);
  }
  else if (ch1 < 1300) {
    executeTrajectoryTrot(-1);
  }
  else if (ch6 > 1700) {
    hipSwayCycle();
  }
  else if (ch6 < 1300) {
    hipSitSmooth();
  }
  else if (ch5 > 1700) {
    frontPushUpCycle();
  }
  else if (ch5 < 1300) {
    backPushUpCycle();
  }
  else {
    setRobotFace(FACE_HOME);
    faceDelay(20);
  }
}
