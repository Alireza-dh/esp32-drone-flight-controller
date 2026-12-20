/*
 * =====================================================
 *  Drone Casting - ESP32 Flight Controller (diagnostic build)
 * =====================================================
 *
 *  Author : Alireza Doosthosseini (github.com/Alireza-dh)
 *  Board  : ESP32 (Arduino core)
 *  IMU    : MPU6050 over I2C (SDA = GPIO21, SCL = GPIO22, 400 kHz)
 *
 *  What this build does:
 *   1. Configures the MPU6050 (DLPF, +/-8 g accelerometer, +/-500 dps gyro)
 *   2. Calibrates gyroscope and accelerometer offsets at start-up
 *   3. Fuses accelerometer and gyroscope with a complementary filter
 *   4. Runs a cascaded PID controller (outer angle loop -> inner rate loop)
 *      for roll and pitch
 *   5. Prints angles, target rates and every P/I/D term over Serial
 *      (115200 baud) so the controller can be tuned on a test stand
 *
 *  Motor output is intentionally disabled in this build:
 *  it is used to verify sensor fusion and PID behaviour before flight.
 */

#include <Wire.h>
#include <math.h>
#include <MPU6050.h>

MPU6050 mpu;

// =====================================================
// MPU6050 CONFIGURATION
// =====================================================

#define SDA_PIN 21
#define SCL_PIN 22

#define MPU_ADDRESS 0x68

// MPU6050 scales
const float ACC_SCALE = 4096.0f;   // +/- 8g
const float GYRO_SCALE = 65.5f;    // +/- 500 dps

// =====================================================
// CALIBRATION VARIABLES
// =====================================================

float RateCalibrationRoll = 0;
float RateCalibrationPitch = 0;
float RateCalibrationYaw = 0;

float AccXCalibration = 0;
float AccYCalibration = 0;
float AccZCalibration = 0;

// =====================================================
// SENSOR VARIABLES
// =====================================================

float AccX, AccY, AccZ;

float RateRoll;
float RatePitch;
float RateYaw;

float AngleRoll;
float AnglePitch;

// =====================================================
// COMPLEMENTARY FILTER
// =====================================================

float complementaryAngleRoll = 0;
float complementaryAnglePitch = 0;

const float alpha = 0.991f;

bool filterInitialized = false;

// =====================================================
// ANGLE PID PARAMETERS
// =====================================================

float PAngleRoll = 2.0f;
float IAngleRoll = 0.5f;
float DAngleRoll = 0.007f;

float PAnglePitch = 2.0f;
float IAnglePitch = 0.5f;
float DAnglePitch = 0.007f;

// =====================================================
// RATE PID PARAMETERS
// =====================================================

float PRateRoll = 0.625f;
float IRateRoll = 2.1f;
float DRateRoll = 0.0088f;

float PRatePitch = 0.625f;
float IRatePitch = 2.1f;
float DRatePitch = 0.0088f;

float PRateYaw = 4.0f;
float IRateYaw = 3.0f;
float DRateYaw = 0.0f;

// =====================================================
// ANGLE PID VARIABLES
// =====================================================

float DesiredAngleRoll = 0;
float DesiredAnglePitch = 0;

float rollangleerror = 0;
float pitchangleerror = 0;

float rollangleintegral = 0;
float pitchangleintegral = 0;

float rollanglepreverror = 0;
float pitchanglepreverror = 0;

float rollanglederivative = 0;
float pitchanglederivative = 0;

float rolltargetrate = 0;
float pitchtargetrate = 0;

// =====================================================
// RATE PID VARIABLES
// =====================================================

float rollrateerror = 0;
float pitchrateerror = 0;

float rollrateintegral = 0;
float pitchrateintegral = 0;

float rollratepreverror = 0;
float pitchratepreverror = 0;

float rollratederivative = 0;
float pitchratederivative = 0;

float rollratepid = 0;
float pitchratepid = 0;

// =====================================================
// PID CONTRIBUTIONS FOR DIAGNOSTICS
// =====================================================

float rollRateP = 0;
float rollRateI = 0;
float rollRateD = 0;

float pitchRateP = 0;
float pitchRateI = 0;
float pitchRateD = 0;

float rollAngleP = 0;
float rollAngleI = 0;
float rollAngleD = 0;

float pitchAngleP = 0;
float pitchAngleI = 0;
float pitchAngleD = 0;

// =====================================================
// TIMING
// =====================================================

unsigned long lastIMUTime = 0;

float dt = 0.004f;

// =====================================================
// MPU6050 REGISTER WRITE
// =====================================================

void writeMPURegister(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

// =====================================================
// INITIALIZE IMU
// =====================================================

void initIMU() {

  mpu.initialize();

  if (!mpu.testConnection()) {

    Serial.println("MPU6050 connection FAILED!");

    while (true) {
      delay(100);
    }
  }

  // Wake up MPU6050
  writeMPURegister(0x6B, 0x00);

  // DLPF configuration
  writeMPURegister(0x1A, 0x05);

  // Accelerometer +/- 8g
  writeMPURegister(0x1C, 0x10);

  // Gyroscope +/- 500 dps
  writeMPURegister(0x1B, 0x08);

  delay(100);

  Serial.println("MPU6050 initialized.");
}

// =====================================================
// GYROSCOPE CALIBRATION
// =====================================================

void calibratempu() {

  long gyroX = 0;
  long gyroY = 0;
  long gyroZ = 0;

  int16_t gx, gy, gz;

  const int samples = 5000;

  Serial.println("Gyroscope calibration...");
  Serial.println("Keep the sensor still.");

  for (int i = 0; i < samples; i++) {

    mpu.getRotation(&gx, &gy, &gz);

    gyroX += gx;
    gyroY += gy;
    gyroZ += gz;

    delay(2);
  }

  RateCalibrationRoll =
      ((float)gyroY / samples) / GYRO_SCALE;

  RateCalibrationPitch =
      ((float)gyroX / samples) / GYRO_SCALE;

  RateCalibrationYaw =
      ((float)gyroZ / samples) / GYRO_SCALE;

  Serial.println("Gyroscope calibration complete.");

  Serial.print("Roll offset: ");
  Serial.println(RateCalibrationRoll, 6);

  Serial.print("Pitch offset: ");
  Serial.println(RateCalibrationPitch, 6);

  Serial.print("Yaw offset: ");
  Serial.println(RateCalibrationYaw, 6);
}

// =====================================================
// ACCELEROMETER CALIBRATION
// =====================================================

void calibrateAccelerometer() {

  long accXSum = 0;
  long accYSum = 0;
  long accZSum = 0;

  int16_t ax, ay, az;

  const int samples = 5000;

  Serial.println("Accelerometer calibration...");
  Serial.println("Keep the sensor flat and still.");

  for (int i = 0; i < samples; i++) {

    mpu.getAcceleration(&ax, &ay, &az);

    accXSum += ax;
    accYSum += ay;
    accZSum += az;

    delay(2);
  }

  AccXCalibration =
      ((float)accXSum / samples) / ACC_SCALE;

  AccYCalibration =
      ((float)accYSum / samples) / ACC_SCALE;

  AccZCalibration =
      ((float)accZSum / samples) / ACC_SCALE - 1.0f;

  Serial.println("Accelerometer calibration complete.");

  Serial.print("Acc X offset: ");
  Serial.println(AccXCalibration, 6);

  Serial.print("Acc Y offset: ");
  Serial.println(AccYCalibration, 6);

  Serial.print("Acc Z offset: ");
  Serial.println(AccZCalibration, 6);
}

// =====================================================
// UPDATE IMU
// =====================================================

void updateIMU() {

  int16_t ax, ay, az;
  int16_t gx, gy, gz;

  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return;
  }

  uint8_t received =
      Wire.requestFrom(MPU_ADDRESS, (uint8_t)14);

  if (received != 14) {
    return;
  }

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();

  Wire.read();
  Wire.read();

  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();

  // Accelerometer
  AccX = (float)ax / ACC_SCALE - AccXCalibration;
  AccY = (float)ay / ACC_SCALE - AccYCalibration;
  AccZ = (float)az / ACC_SCALE - AccZCalibration;

  // Gyroscope axis mapping
  RateRoll =
      (float)gy / GYRO_SCALE - RateCalibrationRoll;

  RatePitch =
      (float)gx / GYRO_SCALE - RateCalibrationPitch;

  RateYaw =
      (float)gz / GYRO_SCALE - RateCalibrationYaw;

  // Accelerometer angles
  AngleRoll =
      -atan2(
        AccX,
        sqrt(AccX * AccX + AccZ * AccZ)
      ) * 57.29578f;

  AnglePitch =
      atan2(
        AccY,
        sqrt(AccY * AccY + AccZ * AccZ)
      ) * 57.29578f;
}

// =====================================================
// COMPLEMENTARY FILTER
// =====================================================

void updateComplementaryFilter() {

  if (!filterInitialized) {

    complementaryAngleRoll = AngleRoll;
    complementaryAnglePitch = AnglePitch;

    filterInitialized = true;

    return;
  }

  complementaryAngleRoll =
      alpha * (complementaryAngleRoll + RateRoll * dt)
      + (1.0f - alpha) * AngleRoll;

  complementaryAnglePitch =
      alpha * (complementaryAnglePitch + RatePitch * dt)
      + (1.0f - alpha) * AnglePitch;

  // Diagnostic angle limits
  complementaryAngleRoll =
      constrain(complementaryAngleRoll, -20.0f, 20.0f);

  complementaryAnglePitch =
      constrain(complementaryAnglePitch, -20.0f, 20.0f);
}

// =====================================================
// RESET PID HISTORY
// =====================================================

void resetPIDHistory() {

  rollangleintegral = 0;
  pitchangleintegral = 0;

  rollrateintegral = 0;
  pitchrateintegral = 0;

  rollanglepreverror = 0;
  pitchanglepreverror = 0;

  rollratepreverror = 0;
  pitchratepreverror = 0;

  rollratepid = 0;
  pitchratepid = 0;
}

// =====================================================
// DIAGNOSTIC CASCADED PID
// =====================================================

void calculatePID() {

  if (dt <= 0.0f || dt > 0.1f) {
    return;
  }

  // -----------------------------------------------
  // ANGLE LOOP
  // -----------------------------------------------

  rollangleerror =
      DesiredAngleRoll - complementaryAngleRoll;

  pitchangleerror =
      DesiredAnglePitch - complementaryAnglePitch;

  rollangleintegral += rollangleerror * dt;
  pitchangleintegral += pitchangleerror * dt;

  rollanglederivative =
      (rollangleerror - rollanglepreverror) / dt;

  pitchanglederivative =
      (pitchangleerror - pitchanglepreverror) / dt;

  rollAngleP = PAngleRoll * rollangleerror;
  rollAngleI = IAngleRoll * rollangleintegral;
  rollAngleD = DAngleRoll * rollanglederivative;

  pitchAngleP = PAnglePitch * pitchangleerror;
  pitchAngleI = IAnglePitch * pitchangleintegral;
  pitchAngleD = DAnglePitch * pitchanglederivative;

  rolltargetrate =
      rollAngleP + rollAngleI + rollAngleD;

  pitchtargetrate =
      pitchAngleP + pitchAngleI + pitchAngleD;

  rollanglepreverror = rollangleerror;
  pitchanglepreverror = pitchangleerror;

  // -----------------------------------------------
  // RATE LOOP
  // -----------------------------------------------

  rollrateerror =
      rolltargetrate - RateRoll;

  pitchrateerror =
      pitchtargetrate - RatePitch;

  rollrateintegral += rollrateerror * dt;
  pitchrateintegral += pitchrateerror * dt;

  rollratederivative =
      (rollrateerror - rollratepreverror) / dt;

  pitchratederivative =
      (pitchrateerror - pitchratepreverror) / dt;

  rollRateP = PRateRoll * rollrateerror;
  rollRateI = IRateRoll * rollrateintegral;
  rollRateD = DRateRoll * rollratederivative;

  pitchRateP = PRatePitch * pitchrateerror;
  pitchRateI = IRatePitch * pitchrateintegral;
  pitchRateD = DRatePitch * pitchratederivative;

  rollratepid =
      rollRateP + rollRateI + rollRateD;

  pitchratepid =
      pitchRateP + pitchRateI + pitchRateD;

  rollratepreverror = rollrateerror;
  pitchratepreverror = pitchrateerror;
}

// =====================================================
// PRINT DIAGNOSTIC DATA
// =====================================================

void printDiagnostics() {

  Serial.print("Roll: ");
  Serial.print(complementaryAngleRoll, 2);

  Serial.print(" | Pitch: ");
  Serial.print(complementaryAnglePitch, 2);

  Serial.print(" | Roll Target Rate: ");
  Serial.print(rolltargetrate, 2);

  Serial.print(" | Pitch Target Rate: ");
  Serial.print(pitchtargetrate, 2);

  Serial.print(" | Roll PID: ");
  Serial.print(rollratepid, 2);

  Serial.print(" | Pitch PID: ");
  Serial.println(pitchratepid, 2);

  Serial.print("RateRoll: ");
  Serial.print(RateRoll, 4);

  Serial.print(" | RatePitch: ");
  Serial.print(RatePitch, 4);

  Serial.print(" | RateYaw: ");
  Serial.println(RateYaw, 4);

  Serial.print("Angle Roll I: ");
  Serial.print(rollAngleI, 4);

  Serial.print(" | Angle Pitch I: ");
  Serial.print(pitchAngleI, 4);

  Serial.print(" | Rate Roll I: ");
  Serial.print(rollRateI, 4);

  Serial.print(" | Rate Pitch I: ");
  Serial.println(pitchRateI, 4);

  Serial.print("Roll P/I/D: ");
  Serial.print(rollRateP, 4);
  Serial.print(" / ");
  Serial.print(rollRateI, 4);
  Serial.print(" / ");
  Serial.println(rollRateD, 4);

  Serial.print("Pitch P/I/D: ");
  Serial.print(pitchRateP, 4);
  Serial.print(" / ");
  Serial.print(pitchRateI, 4);
  Serial.print(" / ");
  Serial.println(pitchRateD, 4);

  Serial.println("--------------------------------");
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  delay(1000);

  Serial.println();
  Serial.println("===== DRON CASTING =====");
  Serial.println("Diagnostic mode only");

  initIMU();

  calibratempu();

  calibrateAccelerometer();

  updateIMU();

  complementaryAngleRoll = AngleRoll;
  complementaryAnglePitch = AnglePitch;

  filterInitialized = true;

  resetPIDHistory();

  lastIMUTime = micros();

  Serial.println("System ready.");
}

// =====================================================
// LOOP
// =====================================================

void loop() {

  unsigned long currentTime = micros();

  dt = (currentTime - lastIMUTime) / 1000000.0f;

  lastIMUTime = currentTime;

  updateIMU();

  updateComplementaryFilter();

  calculatePID();

  printDiagnostics();

  delay(4);
}
