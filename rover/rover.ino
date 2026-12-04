#include <Wire.h>
#include <VL53L0X.h>

// ===================== HARDWARE PINOUT (ARDUINO NANO) =====================
// TB6612FNG Motor Driver
const uint8_t PWMA = 5, AIN1 = 7, AIN2 = 8;    // Rear Left Motor (Channel A)
const uint8_t PWMB = 6, BIN1 = 10, BIN2 = 11;  // Rear Right Motor (Channel B)
const uint8_t STBY = 9;

// Rear N20 Magnetic Quadrature Encoders
const uint8_t ENC_L_A = 2, ENC_L_B = 4;        // INT0 + Direction
const uint8_t ENC_R_A = 3, ENC_R_B = 12;       // INT1 + Direction

// I2C Addresses (SDA = A4, SCL = A5)
const uint8_t MPU6050_ADDR = 0x68;

// ===================== CALIBRATION & THRESHOLDS =====================
// 1. Wheel distance per encoder tick (150 PPR gearbox):
//    - 65 mm diameter wheels -> pi * 6.5 / 150 = 0.1361f cm/tick
//    - 43 mm diameter wheels -> pi * 4.3 / 150 = 0.0901f cm/tick
const float CM_PER_TICK = 0.1361f;

// 2. Cliff safety threshold (mm):
//    Normal flat floor is ~35-50 mm; readings above this trigger emergency stop
const uint16_t CLIFF_THRESHOLD_MM = 65;

// 3. Motor speeds (0-255 PWM)
const int DRIVE_PWM   = 130;
const int TURN_PWM    = 115;
const int REVERSE_PWM = 115;

// 4. PID gains for straight-line heading hold
float Kp = 105.0f;
float Ki = 1.5f;
float Kd = 7.0f;

// ===================== PREDEFINED WAYPOINTS (IN CM) =====================
struct Waypoint {
  float x;
  float y;
};

// Adjust coordinates to fit your test table / arena (Origin = 0,0 facing +X)
Waypoint waypoints[] = {
  {100.0f, 0.0f},   // WP-1: 100 cm straight ahead (+X)
  {100.0f, 80.0f}   // WP-2: 90-deg left turn, 80 cm forward (+Y)
};
const uint8_t NUM_WAYPOINTS = sizeof(waypoints) / sizeof(waypoints[0]);

// ===================== FINITE STATE MACHINE =====================
enum RoverState : uint8_t {
  NAVIGATE_TO_GOAL     = 0,
  CLIFF_EMERGENCY_STOP = 1,
  DETOUR_REVERSE       = 2,
  DETOUR_TURN_RIGHT    = 3,
  DETOUR_DRIVE_SIDE    = 4,
  DETOUR_TURN_LEFT     = 5,
  DETOUR_PROBE_FORWARD = 6,
  WAYPOINT_INSPECT     = 7,
  MISSION_COMPLETE     = 8
};

// ===================== GLOBAL STATE VARIABLES =====================
VL53L0X tof;
bool tofReady = false;

volatile long ticksL = 0;
volatile long ticksR = 0;
long prevTicksL = 0;
long prevTicksR = 0;

float posX = 0.0f;
float posY = 0.0f;
float theta = 0.0f;          // Heading in radians (0 = +X, +PI/2 = +Y)
float gyroZBias = 0.0f;
uint16_t groundDistMM = 35;

RoverState state = NAVIGATE_TO_GOAL;
uint8_t wpIndex = 0;

float totalDistCM = 0.0f;
float maneuverStartDist = 0.0f;
float targetTurnAngle = 0.0f;

float integralErr = 0.0f;
float prevHeadingErr = 0.0f;

unsigned long lastControlMs = 0;
unsigned long lastPrintMs = 0;
unsigned long stateTimerMs = 0;

// ===================== ENCODER INTERRUPTS =====================
void isrEncoderL() {
  if (digitalRead(ENC_L_B) == HIGH) ticksL++;
  else ticksL--;
}

void isrEncoderR() {
  if (digitalRead(ENC_R_B) == HIGH) ticksR--;
  else ticksR++;
}

// ===================== MATH & MOTOR HELPERS =====================
float normalizeAngle(float a) {
  while (a > PI)  a -= TWO_PI;
  while (a < -PI) a += TWO_PI;
  return a;
}

void setMotors(int pwmL, int pwmR) {
  pwmL = constrain(pwmL, -255, 255);
  pwmR = constrain(pwmR, -255, 255);

  // Rear Left Motor (Channel A)
  if (pwmL >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, pwmL);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, -pwmL);
  }

  // Rear Right Motor (Channel B)
  if (pwmR >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, pwmR);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, -pwmR);
  }
}

void stopMotors() {
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}

// ===================== MPU6050 IMU DRIVER =====================
void initMPU6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1
  Wire.write(0x00); // Wake up sensor
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B); // GYRO_CONFIG
  Wire.write(0x00); // +/- 250 deg/s full scale (131 LSB / deg/s)
  Wire.endTransmission(true);

  // Measure stationary Z-axis gyro bias at boot (~1 second)
  long sum = 0;
  const int samples = 250;
  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x47); // GYRO_ZOUT_H
    Wire.endTransmission(false);
    Wire.requestFrom(MPU6050_ADDR, (uint8_t)2,(uint8_t)true);
    int16_t rawZ = (Wire.read() << 8) | Wire.read();
    sum += rawZ;
    delay(4);
  }
  gyroZBias = (sum / (float)samples) / 131.0f;
}

float readGyroZDegPerSec() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x47);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)2, (uint8_t)true);
  int16_t rawZ = (Wire.read() << 8) | Wire.read();
  float gz = (rawZ / 131.0f) - gyroZBias;
  if (fabs(gz) < 0.35f) gz = 0.0f; // Suppress stationary noise
  return gz;
}

// ===================== DEAD RECKONING & PID =====================
void updateDeadReckoning(float dt) {
  float gz = readGyroZDegPerSec();
  theta = normalizeAngle(theta + (gz * DEG_TO_RAD * dt));

  noInterrupts();
  long curL = ticksL;
  long curR = ticksR;
  interrupts();

  long dL = curL - prevTicksL;
  long dR = curR - prevTicksR;
  prevTicksL = curL;
  prevTicksR = curR;

  float dS = ((dL + dR) * 0.5f) * CM_PER_TICK;
  totalDistCM += fabs(dS);
  posX += dS * cos(theta);
  posY += dS * sin(theta);
}

void driveWithHeadingPID(float targetAngle, int basePWM, float dt) {
  float err = normalizeAngle(targetAngle - theta);
  integralErr = constrain(integralErr + err * dt, -0.45f, 0.45f);
  float deriv = (err - prevHeadingErr) / dt;
  prevHeadingErr = err;

  float steer = (Kp * err) + (Ki * integralErr) + (Kd * deriv);
  setMotors(basePWM - (int)steer, basePWM + (int)steer);
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000); // 400 kHz Fast I2C

  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  stopMotors();

  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrEncoderL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrEncoderR, RISING);

  Serial.println(F("Calibrating MPU6050 gyro - keep rover stationary..."));
  initMPU6050();

  tof.setTimeout(20);
  if (tof.init()) {
    tof.setMeasurementTimingBudget(20000); // 20 ms high-speed laser ranging
    tof.startContinuous();
    tofReady = true;
    Serial.println(F("VL53L0X ToF cliff sensor ready."));
  } else {
    Serial.println(F("WARNING: VL53L0X not detected! Check VCC/GND/A4/A5."));
  }

  Serial.println(F("Rover initialized. Starting autonomous run."));
  lastControlMs = millis();
  lastPrintMs = millis();
}

// ===================== MAIN 100 HZ CONTROL LOOP =====================
void loop() {
  unsigned long now = millis();

  if (now - lastControlMs >= 10) { // 100 Hz deterministic loop (10 ms)
    float dt = (now - lastControlMs) / 1000.0f;
    lastControlMs = now;

    // 1. Update (X, Y, theta) odometry
    updateDeadReckoning(dt);

    // 2. Non-blocking VL53L0X laser distance read (checks data-ready flag 0x13)
    if (tofReady && (tof.readReg(0x13) & 0x07) != 0) {
      uint16_t reading = tof.readRangeContinuousMillimeters();
      if (!tof.timeoutOccurred() && reading > 10 && reading < 2000) {
        groundDistMM = reading;
      }
    }

    // 3. Immediate Cliff Safety Override
    if (tofReady && groundDistMM > CLIFF_THRESHOLD_MM &&
        (state == NAVIGATE_TO_GOAL || state == DETOUR_DRIVE_SIDE || state == DETOUR_PROBE_FORWARD)) {
      stopMotors();
      stateTimerMs = now;
      state = CLIFF_EMERGENCY_STOP;
      Serial.print(F("ALERT: CLIFF DETECTED! ToF="));
      Serial.print(groundDistMM);
      Serial.println(F(" mm"));
    }

    // 4. Navigation & Pit-Detour State Machine
    switch (state) {
      case NAVIGATE_TO_GOAL: {
        float dx = waypoints[wpIndex].x - posX;
        float dy = waypoints[wpIndex].y - posY;
        float dist = hypot(dx, dy);

        if (dist <= 5.0f) {
          stopMotors();
          stateTimerMs = now;
          state = WAYPOINT_INSPECT;
          Serial.print(F("Reached Waypoint "));
          Serial.println(wpIndex + 1);
        } else {
          float goalAngle = atan2(dy, dx);
          float angleErr = normalizeAngle(goalAngle - theta);

          if (fabs(angleErr) > 0.26f) { // > ~15 deg: pivot smoothly in place
            integralErr = 0.0f;
            prevHeadingErr = angleErr;
            int dir = (angleErr > 0.0f) ? 1 : -1;
            setMotors(-dir * TURN_PWM, dir * TURN_PWM);
          } else {
            driveWithHeadingPID(goalAngle, DRIVE_PWM, dt);
          }
        }
        break;
      }

      case CLIFF_EMERGENCY_STOP:
        stopMotors();
        if (now - stateTimerMs >= 250) { // Brief settle pause before reversing
          maneuverStartDist = totalDistCM;
          state = DETOUR_REVERSE;
        }
        break;

      case DETOUR_REVERSE:
        if ((totalDistCM - maneuverStartDist) < 6.0f) { // Back up 6 cm from edge
          setMotors(-REVERSE_PWM, -REVERSE_PWM);
        } else {
          stopMotors();
          targetTurnAngle = normalizeAngle(theta - HALF_PI); // 90 deg right
          state = DETOUR_TURN_RIGHT;
        }
        break;

      case DETOUR_TURN_RIGHT:
        if (fabs(normalizeAngle(targetTurnAngle - theta)) > 0.07f) {
          setMotors(TURN_PWM, -TURN_PWM);
        } else {
          stopMotors();
          maneuverStartDist = totalDistCM;
          state = DETOUR_DRIVE_SIDE;
        }
        break;

      case DETOUR_DRIVE_SIDE:
        if ((totalDistCM - maneuverStartDist) < 22.0f) { // Clear 22 cm laterally
          driveWithHeadingPID(targetTurnAngle, DRIVE_PWM, dt);
        } else {
          stopMotors();
          targetTurnAngle = normalizeAngle(theta + HALF_PI); // 90 deg left
          state = DETOUR_TURN_LEFT;
        }
        break;

      case DETOUR_TURN_LEFT:
        if (fabs(normalizeAngle(targetTurnAngle - theta)) > 0.07f) {
          setMotors(-TURN_PWM, TURN_PWM);
        } else {
          stopMotors();
          maneuverStartDist = totalDistCM;
          state = DETOUR_PROBE_FORWARD;
        }
        break;

      case DETOUR_PROBE_FORWARD:
        if ((totalDistCM - maneuverStartDist) < 15.0f) { // Advance 15 cm past pit
          driveWithHeadingPID(targetTurnAngle, DRIVE_PWM, dt);
        } else {
          stopMotors();
          integralErr = 0.0f;
          prevHeadingErr = 0.0f;
          state = NAVIGATE_TO_GOAL; // Recalculates new vector directly to waypoint
        }
        break;

      case WAYPOINT_INSPECT:
        stopMotors();
        if (now - stateTimerMs >= 3000) { // 3-second pause at waypoint
          if (wpIndex + 1 < NUM_WAYPOINTS) {
            wpIndex++;
            integralErr = 0.0f;
            prevHeadingErr = 0.0f;
            state = NAVIGATE_TO_GOAL;
          } else {
            state = MISSION_COMPLETE;
            Serial.println(F("MISSION COMPLETE."));
          }
        }
        break;

      case MISSION_COMPLETE:
        stopMotors();
        break;
    }
  }

  // Print live telemetry to Serial Monitor every 250 ms
  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;
    Serial.print(F("State:")); Serial.print((uint8_t)state);
    Serial.print(F(" | WP:")); Serial.print(wpIndex + 1);
    Serial.print(F(" | X:")); Serial.print(posX, 1);
    Serial.print(F(" | Y:")); Serial.print(posY, 1);
    Serial.print(F(" | Yaw:")); Serial.print(theta * RAD_TO_DEG, 1);
    Serial.print(F(" | ToF:")); Serial.print(groundDistMM);
    Serial.print(F("mm | L:")); Serial.print(ticksL);
    Serial.print(F(" R:")); Serial.println(ticksR);
  }
}

