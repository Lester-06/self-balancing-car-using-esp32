/*
 * ============================================================
 *  ESP32 Self-Balancing Robot (2-wheel inverted pendulum)
 *  File     : SelfBalancingRobot.ino
 *  Board    : ESP32 Dev Module  (Arduino-ESP32 core 3.x)
 *  IMU      : MPU6050 (I2C)
 *  Driver   : TB6612FNG dual H-bridge
 *  Control  : Kalman tilt estimate + PID at 200 Hz
 *  Remote   : Bluetooth Classic (Serial) + live tuning
 * ============================================================
 */

#include <Wire.h>
#include <BluetoothSerial.h>

BluetoothSerial SerialBT;

// ===================== PIN MAP =====================
constexpr uint8_t PIN_SDA  = 21;
constexpr uint8_t PIN_SCL  = 22;

constexpr uint8_t PIN_AIN1 = 25;   // Left motor direction
constexpr uint8_t PIN_AIN2 = 26;
constexpr uint8_t PIN_PWMA = 27;   // Left motor speed (PWM)

constexpr uint8_t PIN_BIN1 = 32;   // Right motor direction
constexpr uint8_t PIN_BIN2 = 33;
constexpr uint8_t PIN_PWMB = 14;   // Right motor speed (PWM)

constexpr uint8_t PIN_STBY = 13;   // TB6612 standby (HIGH = enabled)
constexpr uint8_t PIN_LED  = 2;    // Onboard status LED

// ===================== IMU =====================
constexpr uint8_t MPU_ADDR     = 0x68;
constexpr float   GYRO_LSB_DPS = 131.0f;  // ±250 °/s range
// If the robot falls the WRONG way, flip IMU_SIGN and GYRO_SIGN together.
constexpr float   IMU_SIGN     = 1.0f;
constexpr float   GYRO_SIGN    = 1.0f;

// ===================== MOTORS =====================
constexpr int  PWM_FREQ       = 20000;  // 20 kHz (silent)
constexpr int  PWM_RES_BITS   = 8;      // 0..255
constexpr int  PWM_MAX        = 255;
constexpr int  MOTOR_DEADZONE = 45;     // Minimum PWM to overcome friction
constexpr bool LEFT_INVERT    = false;  // Flip if a motor spins backwards
constexpr bool RIGHT_INVERT   = true;

// ===================== CONTROL =====================
constexpr uint32_t LOOP_PERIOD_US = 5000;   // 200 Hz control loop
constexpr float    FALL_ANGLE     = 45.0f;  // Cut motors beyond this tilt
constexpr float    RECOVER_ANGLE  = 8.0f;   // Re-arm when upright again
constexpr float    I_LIMIT        = 80.0f;  // Anti-windup clamp (PWM)
constexpr float    MOVE_LEAN_DEG  = 4.0f;   // Lean amount for F/B commands
constexpr float    TURN_PWM       = 50.0f;  // Differential for L/R commands
constexpr uint32_t CMD_TIMEOUT_MS = 300;    // Stop if remote goes silent

// ===================== STATE =====================
struct Gains {
  float kp   = 15.0f;   // PWM per degree of tilt
  float ki   = 0.5f;    // Integral gain
  float kd   = 0.8f;    // PWM per deg/s of tilt rate (gyro D-term)
  float trim = 0.0f;    // Balance point offset (degrees)
};
Gains gains;

// Two-state Kalman filter: angle + gyro bias
struct Kalman {
  float Q_angle = 0.001f;
  float Q_bias  = 0.003f;
  float R_meas  = 0.03f;

  float angle = 0.0f;
  float bias  = 0.0f;
  float rate  = 0.0f;
  float P[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};

  float update(float newAngle, float newRate, float dt) {
    rate = newRate - bias;
    angle += dt * rate;

    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    float S  = P[0][0] + R_meas;
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;

    float y = newAngle - angle;
    angle += K0 * y;
    bias  += K1 * y;

    float P00 = P[0][0];
    float P01 = P[0][1];
    P[0][0] -= K0 * P00;
    P[0][1] -= K0 * P01;
    P[1][0] -= K1 * P00;
    P[1][1] -= K1 * P01;

    return angle;
  }
};
Kalman kf;

float angleOffset = 0.0f;   // Mounting/zero offset found at boot
float integral    = 0.0f;
float moveLean    = 0.0f;   // Set by F/B commands
float turnCmd     = 0.0f;   // Set by L/R commands
float lastOut     = 0.0f;
bool  fallen      = false;

uint32_t lastLoopUs   = 0;
uint32_t lastCmdMs    = 0;
uint32_t lastTelemMs  = 0;
String   btBuffer;

// ===================== I2C / MPU6050 =====================
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static int16_t readInt16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;

  mpuWrite(0x6B, 0x00);   // PWR_MGMT_1: wake up
  delay(100);
  mpuWrite(0x1A, 0x03);   // CONFIG: DLPF ~44 Hz
  mpuWrite(0x19, 0x04);   // SMPLRT_DIV: 1 kHz / 5 = 200 Hz
  mpuWrite(0x1B, 0x00);   // GYRO_CONFIG: ±250 °/s
  mpuWrite(0x1C, 0x00);   // ACCEL_CONFIG: ±2 g
  return true;
}

void readIMU(float &accAngleDeg, float &gyroRateDps) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                        // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true);

  int16_t ax = readInt16();
  readInt16();                             // accel Y (unused)
  int16_t az = readInt16();
  readInt16();                             // temperature (unused)
  readInt16();                             // gyro X (unused)
  int16_t gy = readInt16();                // gyro Y = pitch rate
  readInt16();                             // gyro Z (unused)

  accAngleDeg = IMU_SIGN * atan2f((float)ax, (float)az) * RAD_TO_DEG;
  gyroRateDps = GYRO_SIGN * ((float)gy / GYRO_LSB_DPS);
}

// ===================== CALIBRATION =====================
void calibrateLevel() {
  Serial.println("Calibrating: hold robot UPRIGHT and still...");
  report_blink_wait();
  float sum = 0.0f;
  int   n   = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 2500) {
    float a, g;
    readIMU(a, g);
    sum += a;
    n++;
    delay(5);
  }
  angleOffset = sum / n;
  kf.angle = 0.0f;
  kf.bias  = 0.0f;
  Serial.printf("Angle offset = %.2f deg\n", angleOffset);
}

void report_blink_wait() {
  for (int i = 0; i < 6; i++) {
    digitalWrite(PIN_LED, i % 2);
    delay(150);
  }
  digitalWrite(PIN_LED, LOW);
}

// ===================== MOTOR CONTROL =====================
int applyDeadzone(float v) {
  if (fabsf(v) < 1.0f) return 0;
  int sign = (v > 0) ? 1 : -1;
  int mag  = (int)fabsf(v);
  if (mag > PWM_MAX) mag = PWM_MAX;
  return sign * (MOTOR_DEADZONE + (mag * (PWM_MAX - MOTOR_DEADZONE)) / PWM_MAX);
}

void driveMotor(uint8_t pwmPin, uint8_t in1, uint8_t in2, bool invert, int v) {
  if (invert) v = -v;
  digitalWrite(in1, v >= 0 ? HIGH : LOW);
  digitalWrite(in2, v >= 0 ? LOW  : HIGH);
  int duty = abs(v);
  if (duty > PWM_MAX) duty = PWM_MAX;
  ledcWrite(pwmPin, duty);
}

void stopMotors() {
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

// ===================== BALANCE CONTROL =====================
float computeOutput(float angle, float rate, float dt) {
  // Integrate true tilt error (not the remote lean), so the integrator
  // doesn't fight deliberate forward/backward movement.
  integral += gains.ki * (angle - gains.trim) * dt;
  integral  = constrain(integral, -I_LIMIT, I_LIMIT);

  float target = gains.trim + moveLean;
  float error  = angle - target;

  // Derivative uses the gyro rate directly -> no derivative kick on setpoint change
  return gains.kp * error + integral + gains.kd * rate;
}

// ===================== BLUETOOTH =====================
void report(const String &msg) {
  Serial.println(msg);
  SerialBT.println(msg);
}

void printGains() {
  report("Kp=" + String(gains.kp, 2) +
         " Ki=" + String(gains.ki, 2) +
         " Kd=" + String(gains.kd, 2) +
         " Trim=" + String(gains.trim, 2));
}

void handleDriveKey(char k) {
  lastCmdMs = millis();
  switch (k) {
    case 'F': moveLean =  MOVE_LEAN_DEG; break;
    case 'B': moveLean = -MOVE_LEAN_DEG; break;
    case 'L': turnCmd  =  TURN_PWM;      break;
    case 'R': turnCmd  = -TURN_PWM;      break;
    case 'S': moveLean = 0.0f; turnCmd = 0.0f; break;
  }
}

// Commands: P<val> I<val> D<val> T<val> G (get)
void parseLine(const String &line) {
  if (line.length() == 0) return;
  char key = (char)toupper(line.charAt(0));
  float val = line.substring(1).toFloat();

  switch (key) {
    case 'P': gains.kp   = val; break;
    case 'I': gains.ki   = val; break;
    case 'D': gains.kd   = val; break;
    case 'T': gains.trim = val; break;
    case 'G': break;
    default:  return;
  }
  printGains();
}

void handleBluetooth() {
  while (SerialBT.available()) {
    char c = (char)SerialBT.read();
    char u = (char)toupper(c);

    if (c == '\r' || c == '\n') {
      if (btBuffer.length() > 0) {
        parseLine(btBuffer);
        btBuffer = "";
      }
    }
    else if (btBuffer.length() == 0 &&
             (u == 'F' || u == 'B' || u == 'L' || u == 'R' || u == 'S')) {
      handleDriveKey(u);             // Single-key drive commands
    }
    else {
      btBuffer += c;                 // Tuning command in progress
      if (btBuffer.length() > 32) btBuffer = "";
    }
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32-Balance-Bot");

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_LED,  OUTPUT);
  digitalWrite(PIN_STBY, HIGH);

  ledcAttach(PIN_PWMA, PWM_FREQ, PWM_RES_BITS);   // Core 3.x API
  ledcAttach(PIN_PWMB, PWM_FREQ, PWM_RES_BITS);
  stopMotors();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  if (!mpuInit()) {
    Serial.println("ERROR: MPU6050 not found! Check wiring.");
    while (true) {                              // Fast blink = fault
      digitalWrite(PIN_LED, HIGH); delay(100);
      digitalWrite(PIN_LED, LOW);  delay(100);
    }
  }

  calibrateLevel();

  lastLoopUs = micros();
  lastCmdMs  = millis();
  Serial.println("Ready. Format: angle,rate,output");
}

// ===================== MAIN LOOP =====================
void loop() {
  handleBluetooth();

  // Safety: if the remote goes silent, stop moving and turning
  if (millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    moveLean = 0.0f;
    turnCmd  = 0.0f;
  }

  // Fixed-rate control loop
  uint32_t now = micros();
  if (now - lastLoopUs < LOOP_PERIOD_US) return;
  float dt = (now - lastLoopUs) * 1e-6f;
  lastLoopUs = now;

  // 1) Sense + estimate tilt
  float accAngle, gyroRate;
  readIMU(accAngle, gyroRate);
  float angle = kf.update(accAngle - angleOffset, gyroRate, dt);

  // 2) Fall detection / recovery
  if (fallen) {
    if (fabsf(angle) < RECOVER_ANGLE) {
      fallen = false;
      integral = 0.0f;
    } else {
      stopMotors();
      digitalWrite(PIN_LED, LOW);
      return;
    }
  } else if (fabsf(angle) > FALL_ANGLE) {
    fallen = true;
    stopMotors();
    return;
  }

  // 3) PID balance output
  float out = computeOutput(angle, kf.rate, dt);
  lastOut = out;

  // 4) Steering mix + deadzone compensation
  float leftCmd  = constrain(out - turnCmd, -PWM_MAX, PWM_MAX);
  float rightCmd = constrain(out + turnCmd, -PWM_MAX, PWM_MAX);

  driveMotor(PIN_PWMA, PIN_AIN1, PIN_AIN2, LEFT_INVERT,  applyDeadzone(leftCmd));
  driveMotor(PIN_PWMB, PIN_BIN1, PIN_BIN2, RIGHT_INVERT, applyDeadzone(rightCmd));

  digitalWrite(PIN_LED, HIGH);

  // 5) Telemetry (Serial Plotter friendly), every 100 ms
  if (millis() - lastTelemMs >= 100) {
    lastTelemMs = millis();
    Serial.printf("%.2f,%.2f,%.1f\n", angle, kf.rate, lastOut);
  }
}
