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
float headingKp = 12.0f; // strong P
float headingKi = 0.25f;
float headingKd = 0.90f;
float headingLastError = 0.0f;

// turn PID
float turnKp = 5.0f;
float turnKi = 0.08f;
float turnKd = 0.35f;

// PWM limits
const int MIN_TURN_PWM = 48;
const int MAX_TURN_PWM = 95;
const int MIN_DRIVE_PWM = 45;
const int MAX_DRIVE_PWM = 200;
const float TURN_DEADZONE = 1.2f;

// wiggle
float wigAmp = 22.0f;
float wigFreq = 4.0f;

// mission timing and distance
unsigned long missionStartMs = 0;
float totalMissionDistanceCm = 764.0f;
float distanceFinishedSoFarCm = 0.0f;
float desiredMissionTimeSeconds = 23.3f;

void readEncoder() {
  int b = digitalRead(ENCB);
  pos += (b > 0) ? 1 : -1;
}

void stop() {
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

// speed controller
int getDynamicSpeed(long currentTicks) {
  float elapsed = (millis() - missionStartMs) * 0.001f;
  float timeRem = desiredMissionTimeSeconds - elapsed;
  float distDone = distanceFinishedSoFarCm + (abs(currentTicks) * (PI * WHEEL_DIAMETER_CM / ENCODER_PPR));
  float distRem = totalMissionDistanceCm - distDone;

  // switch to fixed sprint speed near end of distance or time
  if (distRem < 150.0f || timeRem < 2.0f) {
    return 60;
  }

  float vReq = distRem / timeRem;
  return constrain((int)(40 * (vReq / 5.8f)), MIN_DRIVE_PWM, MAX_DRIVE_PWM);
}


void drive(float cm, bool forward) {
  pos = 0;
  float integralH = 0;
  float lastErr = 0;
  long targetTicks = (long)(cm * (ENCODER_PPR / (PI * WHEEL_DIAMETER_CM)));
  unsigned long lastLoop = millis();

  while (abs(pos) < targetTicks) {
    updateGyro();
    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.01f;
    lastLoop = now;

    int baseSpeed = getDynamicSpeed(pos);
    float err = getAngleError(globalTargetHeading, yawWrapped);

    integralH = constrain(integralH + (err * dt), -15, 15);
    float derivative = (err - lastErr) / dt;
    float corr = (headingKp * err + headingKi * integralH + headingKd * derivative) * 4.0f;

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
    delay(10);
  }
  distanceFinishedSoFarCm += cm;
  stop();
  delay(100);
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

    if (fabs(err) < TURN_DEADZONE || (millis() - start > 2000)) break;
    delay(10);
  }

  // short opposite pulse to curb spin momentum
  if (getAngleError(globalTargetHeading, yawWrapped) > 0) {
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  }
  analogWrite(ENA, 115); analogWrite(ENB, 115);
  delay(45);
  stop();
  missionStartMs += (millis() - start);
  delay(100);
}

void move(float dist) {
  if (dist == 0) return;
  drive(fabs(dist), (dist > 0));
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
    missionStartMs = millis();
    globalTargetHeading = 0;
    distanceFinishedSoFarCm = 0;

    // mission path
    move(93.0);
    turn(90.0);
    move(61.0);
    move(-189.0);
    turn(90.0);
    move(61.0);
    turn(-90.0);
    move(27.0);
    move(-93.0);
    turn(-90.0);
    move(144.0);
    turn(90.0);
    move(61.0);
    move(-61.0);

    while(1) stop();
  }
}
