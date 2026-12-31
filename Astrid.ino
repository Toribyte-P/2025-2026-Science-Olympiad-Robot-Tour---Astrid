#include <Wire.h>
#include <math.h>

// pins
#define ENCA 2
#define ENCB 3
#define ENA 10
#define IN1 9
#define IN2 8
#define ENB 5
#define IN3 7
#define IN4 6
#define START_BUTTON 13

// wheel
volatile long pos = 0;
#define WHEEL_DIAMETER_CM 5.08f
#define ENCODER_PPR 400

// gyroscope!
#define MPU_ADDR 0x68
const float GYRO_LSB_PER_DEG = 131.0f;
float yawWrapped = 0.0f;
float gyroBiasZ = 0.0f;
unsigned long lastGyroMillis = 0;

// global navigation
float globalTargetHeading = 0.0f;

// heading PID
float headingKp = 12.0f;
float headingKi = 0.25f;
float headingKd = 0.90f;

// turn PID
float turnKp = 5.5f;
float turnKi = 0.10f;
float turnKd = 0.40f;

// PWM limits
const int CRUISE_SPEED_PWM = 150;
const int MIN_DRIVE_PWM = 50;
const int MAX_DRIVE_PWM = 220;
const int MIN_TURN_PWM = 55;
const int MAX_TURN_PWM = 110;
const float TURN_DEADZONE = 1.5f;

// wiggle
float wigAmp = 12.0f;
float wigFreq = 5.0f;


void readEncoder() {
  int b = digitalRead(ENCB);
  pos += (b > 0) ? 1 : -1;
}

void stopMotors() {
  analogWrite(ENA, 0); analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void updateGyro() {
  unsigned long now = millis();
  float dt = (now - lastGyroMillis) * 0.001f;
  if (dt <= 0) dt = 0.001f;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 2);
  int16_t gzRaw = (Wire.read() << 8) | Wire.read();
  float gz = (gzRaw / GYRO_LSB_PER_DEG) - gyroBiasZ;
  yawWrapped += gz * dt;
  while (yawWrapped > 180.0f) yawWrapped -= 360.0f;
  while (yawWrapped <= -180.0f) yawWrapped += 360.0f;
  lastGyroMillis = now;
}

float getAngleError(float target, float current) {
  float err = target - current;
  while (err > 180.0f) err -= 360.0f;
  while (err <= -180.0f) err += 360.0f;
  return err;
}


void drive(float cm, bool forward, bool isLastMove) {
  pos = 0;
  float integralH = 0, lastErr = 0;
  long targetTicks = (long)(cm * (ENCODER_PPR / (PI * WHEEL_DIAMETER_CM)));
  unsigned long lastLoop = millis();

  while (abs(pos) < targetTicks) {
    updateGyro();
    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.01f;
    lastLoop = now;

    int baseSpeed = CRUISE_SPEED_PWM;

    // slow down near end of final move
    if (isLastMove) {
      long ticksLeft = targetTicks - abs(pos);
      float cmLeft = ticksLeft * (PI * WHEEL_DIAMETER_CM / ENCODER_PPR);
      if (cmLeft < 18.0f) baseSpeed = 60;
    }

    float err = getAngleError(globalTargetHeading, yawWrapped);
    integralH = constrain(integralH + (err * dt), -20, 20);
    float corr = (headingKp * err + headingKi * integralH + headingKd * (err - lastErr) / dt) * 4.0f;
    float wiggle = sin(now * 0.001f * wigFreq * 2.0 * PI) * wigAmp;

    int lp, rp;
    if (forward) {
      lp = constrain(baseSpeed - (int)corr + (int)wiggle, MIN_DRIVE_PWM, MAX_DRIVE_PWM);
      rp = constrain(baseSpeed + (int)corr - (int)wiggle, MIN_DRIVE_PWM, MAX_DRIVE_PWM);
      digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); // forward
      digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); // forward
    } else {
      lp = constrain(baseSpeed + (int)corr + (int)wiggle, MIN_DRIVE_PWM, MAX_DRIVE_PWM);
      rp = constrain(baseSpeed - (int)corr - (int)wiggle, MIN_DRIVE_PWM, MAX_DRIVE_PWM);
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); // backward
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); // backward
    }
    analogWrite(ENA, lp); analogWrite(ENB, rp);
    lastErr = err;
    delay(7);
  }
  stopMotors();
  delay(50);
}

void turnToGlobal(float target) {
  while (target <= -180.0f) target += 360.0f;
  while (target > 180.0f) target -= 360.0f;
  globalTargetHeading = target;

  float integral = 0, lastErr = 0;
  unsigned long start = millis();
  unsigned long lastLoop = millis();

  while (true) {
    updateGyro();
    float err = getAngleError(globalTargetHeading, yawWrapped);
    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.01f;
    lastLoop = now;

    if (fabs(err) < 15.0f) integral += err * dt;
    float out = (turnKp * err) + (turnKi * integral) + (turnKd * (err - lastErr) / dt);
    lastErr = err;

    int pwm = constrain(fabs(out), MIN_TURN_PWM, MAX_TURN_PWM);

    if (out > 0) { // left
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
    } else { // right
      digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    }
    analogWrite(ENA, pwm); analogWrite(ENB, pwm);

    if (fabs(err) < TURN_DEADZONE || (millis() - start > 1500)) break;
    delay(7);
  }

  if (getAngleError(globalTargetHeading, yawWrapped) > 0) {
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  }
  analogWrite(ENA, 130); analogWrite(ENB, 130);
  delay(40);
  stopMotors();
  delay(50);
}

void move(float dist, bool isLastMove = false) {
  if (dist == 0) return;
  drive(fabs(dist), (dist > 0), isLastMove);
}

void turn(float degrees) {
  globalTargetHeading -= degrees;
  turnToGlobal(globalTargetHeading);
}


void setup() {
  pinMode(ENCA, INPUT_PULLUP); pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA), readEncoder, RISING);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(START_BUTTON, INPUT_PULLUP);
  Wire.begin();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();

  // calibrate gyro bias
  float sum = 0;
  for (int i = 0; i < 400; i++) {
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x47); Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 2);
    sum += (int16_t)((Wire.read() << 8) | Wire.read());
    delay(3);
  }
  gyroBiasZ = (sum / 400.0f) / GYRO_LSB_PER_DEG;
}

void loop() {
  if (digitalRead(START_BUTTON) == LOW) {
    delay(500);
    globalTargetHeading = 0;

    // mission path
    move(29.0);
    turn(-90.0);
    move(61.0);
    turn(90.0);
    move(61.0);
    turn(-90.0);
    move(61.0);
    turn(-90.0);
    move(61.0);
    move(-61.0);
    turn(-90.0);
    move(189.0);
    turn(-90.0);
    move(189.0);
    move(-61.0);
    turn(-90.0);
    move(61.0);
    turn(90.0);
    move(61.0);
    turn(90.0);
    turn(90.0);
    move(124.0);
    move(-124.0);
    turn(90.0);
    move(124.0);
    turn(-90.0);
    move(61.0);
    move(-61.0);
    turn(-90.0);
    move(61.0);
    turn(90.0);
    move(61.0, true);

    while(1) stopMotors();
  }
}
