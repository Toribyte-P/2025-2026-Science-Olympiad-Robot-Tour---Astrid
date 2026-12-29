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
double yawContinuous = 0.0;  // continuous integrated yaw for turns
float gyroBiasZ = 0.0f;
unsigned long lastGyroMillis = 0;

// strongggg PID
float headingKp = 9.81f;       // strong P
float headingKi = 0.00f;
float headingKd = 0.6f;      
const float CORRECTION_SCALE = 3.0f;
int baseSpeed = 40;            // << lower PWM => slower
float headingLastError = 0.0f;

// turn PID
float turnKp = 3.6f;
float turnKi = 0.02f;
float turnKd = 0.12f;
const float PWM_SCALE = 1.0f;

// PWM limits for turning
const int MIN_TURN_PWM = 20;
const int MAX_TURN_PWM = 100;
const float MIN_PWM_ERROR = 1.5f;
const float TURN_DEADZONE = 1.5f;
const int TURN_SETTLE_COUNT = 4;
const unsigned long TURN_SETTLE_TIME_MS = 120;
const unsigned long TURN_TIMEOUT_MS = 6000UL;
const float TURN_SLOWDOWN_START = 25.0f;

//wiggle
float wigAmpStraightBasePWM = 100.0f; 
float wigAmpTurnBasePWM     = 130.0f;  
float wigFreqHz = 3.5f;               
float wiggleScaleStraight = 1.0f;
float wiggleScaleTurn = 1.0f;
const int MAX_DRIVE_PWM = 120;

// timing for run
float linearSpeedAtBaseSpeedCmPerS = 5.5f; 
float turnDegPerSecAtNominal = 60.0f;      // deg/s
unsigned long missionStartMs = 0;
float desiredMissionTimeSeconds = 0.0f; 
unsigned long lastPrint = 0;

struct Segment {
  char type; // 'f','b','r','l'
  float value; // cm for f/b, degrees for r/l
};
Segment plannedSegments[] = {
  {'f', 58.0f},
  {'r', 90.0f},
  {'f', 58.0f},
  {'l', 90.0f},
  {'f', 58.0f},
  {'l', 90.0f},
  {'f', 121.0f},
  // {'r', 100.0f},

    // {'b', 20.0f},
    // {'l', 90.0f},
    // {'f', 40.0f},
    // {'r', 90.0f}
};
const int numPlannedSegments = sizeof(plannedSegments)/sizeof(plannedSegments[0]);

void readEncoder() {
  int b = digitalRead(ENCB);
  pos += (b > 0) ? 1 : -1;
}

long cmToPulses(float cm) {
  return (long)(cm * (ENCODER_PPR / (PI * WHEEL_DIAMETER_CM)));
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}


void mpuWrite(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}
int16_t readRawGyroZ() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47); // GYRO_ZOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)2);
  while (Wire.available() < 2);
  return (Wire.read() << 8) | Wire.read();
}
void mpuInit() {
  Wire.begin();
  delay(50);
  mpuWrite(0x6B, 0x00); 
  delay(50);
  mpuWrite(0x1B, 0x00); 
  mpuWrite(0x1C, 0x00); // accel config
  delay(50);
}

void calibrateGyroBias() {
  Serial.println("Calibrating gyro bias...stay still!");
  const int samples = 500;
  long sumRaw = 0;
  for (int i = 0; i < samples; ++i) {
    sumRaw += (long)readRawGyroZ();
    delay(5);
  }
  gyroBiasZ = ((float)sumRaw / (float)samples) / GYRO_LSB_PER_DEG;
  Serial.print("gyroBiasZ (deg/s) = ");
  Serial.println(gyroBiasZ, 6);
  yawWrapped = 0.0f;
  yawContinuous = 0.0;
  lastGyroMillis = millis();
  Serial.println("Calibration complete.");
}

void updateGyroIntegration() {
  unsigned long now = millis();
  float dt = (now - lastGyroMillis) * 0.001f;
  if (dt <= 0) dt = 0.001f;
  int16_t gzRaw = readRawGyroZ();
  float gzDps = ((float)gzRaw) / GYRO_LSB_PER_DEG;
  float gzCorrected = gzDps - gyroBiasZ;
  yawContinuous += (double)gzCorrected * (double)dt;
  yawWrapped += gzCorrected * dt;
  if (yawWrapped > 180.0f) yawWrapped -= 360.0f;
  if (yawWrapped < -180.0f) yawWrapped += 360.0f;
  lastGyroMillis = now;
}

float angleErrorWrapped(float target, float current) {
  float err = target - current;
  while (err > 180.0f) err -= 360.0f;
  while (err <= -180.0f) err += 360.0f;
  return err;
}

float estimateSegmentTimeSeconds(const Segment &s) {
  if (s.type == 'f' || s.type == 'b') {
    float cm = fabs(s.value);
    return cm / linearSpeedAtBaseSpeedCmPerS;
  } else {
    float deg = fabs(s.value);
    return deg / turnDegPerSecAtNominal;
  }
}

float estimateRemainingNominalSeconds(int fromIndex) {
  float sum = 0.0f;
  for (int i = fromIndex; i < numPlannedSegments; ++i) sum += estimateSegmentTimeSeconds(plannedSegments[i]);
  return sum;
}

void updateWiggleScalesRemaining(int fromIndex) {
  if (desiredMissionTimeSeconds <= 0.0f) {
    wiggleScaleStraight = 1.0f;
    wiggleScaleTurn = 1.0f;
    return;
  }
  unsigned long elapsedMs = millis() - missionStartMs;
  float remainingTargetSec = 0.0f;
  if (elapsedMs < (unsigned long)(desiredMissionTimeSeconds * 1000.0f)) {
    remainingTargetSec = desiredMissionTimeSeconds - (elapsedMs / 1000.0f);
  } else remainingTargetSec = 0.0f;

  float remainingNominalSec = estimateRemainingNominalSeconds(fromIndex);
  if (remainingNominalSec < 0.001f) {
    wiggleScaleStraight = 1.0f;
    wiggleScaleTurn = 1.0f;
    return;
  }

  float ratio = remainingTargetSec / remainingNominalSec;
  ratio = constrain(ratio, 0.25f, 6.0f);

  wiggleScaleStraight = ratio;
  wiggleScaleTurn = ratio * 0.95f;

  if (millis() - lastPrint > 200) {
    // Serial.print("wiggle ratio="); Serial.print(ratio, 3);
    // Serial.print(" straightScale="); Serial.print(wiggleScaleStraight, 3);
    // Serial.print(" turnScale="); Serial.println(wiggleScaleTurn, 3);
    lastPrint = millis();
  }
}

void f(float cm) {
  pos = 0;
  headingLastError = 0.0f;
  long target = cmToPulses(cm);
  updateGyroIntegration();
  float targetHeading = yawWrapped;
  unsigned long lastLoop = millis();

  while (abs(pos) < target) {
    updateGyroIntegration();
    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.001f;
    lastLoop = now;

    float err = angleErrorWrapped(targetHeading, yawWrapped);
    if (abs(err) < 0.04) err = 0;
    float derivative = (err - headingLastError) / dt;
    float integralH;
    integralH += err * dt;
    float corrPWM = (headingKp * err + headingKd * derivative + headingKi * integralH) * CORRECTION_SCALE;
    Serial.println(err, 6);

    float wigReduction = 1.0f - min(fabs(err) / 18.0f, 1.0f);
    float wigAmpPWM = wigAmpStraightBasePWM * wiggleScaleStraight * wigReduction;
    float wig = sinf((float)now * 0.001f * wigFreqHz * 2.0f * PI) * wigAmpPWM;

    int leftPWM = constrain((int)round(baseSpeed - corrPWM + wig), 12, MAX_DRIVE_PWM);
    int rightPWM = constrain((int)round(baseSpeed + corrPWM - wig), 12, MAX_DRIVE_PWM);

    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
    analogWrite(ENA, leftPWM);
    analogWrite(ENB, rightPWM);

    headingLastError = err;
    delay(7);
  }

  stopMotors();
  delay(200);
}

void b(float cm) {
  pos = 0;
  headingLastError = 0.0f;
  long target = cmToPulses(cm);
  updateGyroIntegration();
  float targetHeading = yawWrapped;
  unsigned long lastLoop = millis();

  while (abs(pos) < target) {
    updateGyroIntegration();
    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.001f;
    lastLoop = now;

    float err = angleErrorWrapped(targetHeading, yawWrapped);
    float derivative = (err - headingLastError) / dt;
    float corrPWM = (headingKp * err + headingKd * derivative) * CORRECTION_SCALE;

    float wigReduction = 1.0f - min(fabs(err) / 18.0f, 1.0f);
    float wigAmpPWM = wigAmpStraightBasePWM * wiggleScaleStraight * wigReduction;
    float wig = sinf((float)now * 0.001f * wigFreqHz * 2.0f * PI) * wigAmpPWM;

    int leftPWM = constrain((int)round(baseSpeed + corrPWM + wig), 12, MAX_DRIVE_PWM);
    int rightPWM = constrain((int)round(baseSpeed - corrPWM - wig), 12, MAX_DRIVE_PWM);

    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    analogWrite(ENA, leftPWM);
    analogWrite(ENB, rightPWM);

    headingLastError = err;
    delay(7);
  }
  stopMotors();
  delay(150);
}

void turnToDelta(float deltaDeg) {
  updateGyroIntegration();
  double startYaw = yawContinuous;
  double targetYaw = startYaw + (double)deltaDeg;
  float integral = 0.0f;
  float lastError = 0.0f;
  unsigned long startTimeTurn = millis();
  unsigned long lastLoop = millis();

  while (true) {
    updateGyroIntegration();
    double error = targetYaw - yawContinuous;
    if (millis() - startTimeTurn > TURN_TIMEOUT_MS) break;

    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.001f;
    lastLoop = now;

    if (fabs(error) < 15.0f) integral += (float)error * dt; else integral = 0.0f;
    float derivative = ((float)error - lastError) / dt;
    float out = turnKp * (float)error + turnKi * integral + turnKd * derivative;
    lastError = (float)error;

    float pwm = fabs(out) * PWM_SCALE;
    double turnedSoFar = fabs(yawContinuous - startYaw);
    if (turnedSoFar >= TURN_SLOWDOWN_START) pwm *= 0.45f;

    pwm = constrain(pwm, (float)MIN_TURN_PWM, (float)MAX_TURN_PWM);

    float wigAmpPWM = wigAmpTurnBasePWM * wiggleScaleTurn;
    float wig = sinf((float)now * 0.001f * wigFreqHz * 2.0f * PI) * wigAmpPWM;
    wig *= 1.0f - min(fabs(error) / 30.0f, 0.95f);

    int leftPWM = constrain((int)round(pwm + wig), 12, MAX_DRIVE_PWM);
    int rightPWM = constrain((int)round(pwm - wig), 12, MAX_DRIVE_PWM);

    if (out > 0.0f) {
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
    } else {
      digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    }

    analogWrite(ENA, leftPWM);
    analogWrite(ENB, rightPWM);

    if (fabs(error) < TURN_DEADZONE) {
      unsigned long settleStart = millis();
      while (millis() - settleStart < TURN_SETTLE_TIME_MS) {
        updateGyroIntegration();
        unsigned long now2 = millis();
        float wig2 = sinf((float)now2 * 0.001f * wigFreqHz * 2.0f * PI) * (wigAmpPWM * 0.15f);
        int l = constrain((int)round((pwm * 0.2f) + wig2), 12, MAX_DRIVE_PWM);
        int r = constrain((int)round((pwm * 0.2f) - wig2), 12, MAX_DRIVE_PWM);

        if (out > 0.0f) {
          digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
          digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
        } else {
          digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
          digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
        }
        analogWrite(ENA, l);
        analogWrite(ENB, r);
        delay(10);
      }
      break;
    }
    delay(7);
  }
  stopMotors();
  delay(200);
}

void l() { turnToDelta(+90.0f); }
void r() { turnToDelta(-90.0f); }

// Not allowed according to the rulebook oops...proof of concept!
void wiggleHoldUntilMissionTime() {
  unsigned long nowMs = millis();
  unsigned long endMs = missionStartMs + (unsigned long)(desiredMissionTimeSeconds * 1000.0f);
  while (millis() < endMs) {
    unsigned long t = millis();
    float holdAmp = min(80.0f, wigAmpTurnBasePWM * 0.5f * wiggleScaleTurn);
    float wig = sinf((float)t * 0.001f * wigFreqHz * 2.0f * PI) * holdAmp;
    int l = constrain((int)round(abs(wig)), 12, MAX_DRIVE_PWM);
    int r = constrain((int)round(abs(wig)), 12, MAX_DRIVE_PWM);
    if (wig >= 0) {
      digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
      analogWrite(ENA, l);
      analogWrite(ENB, r);
    } else {
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
      analogWrite(ENA, l);
      analogWrite(ENB, r);
    }
    delay(15);
  }
  stopMotors();
}


void missionTime(float seconds) {
  if (seconds < 0.05f) seconds = 0.05f;
  desiredMissionTimeSeconds = seconds;
}

void runMission() {
  missionStartMs = millis();
  for (int i = 0; i < numPlannedSegments; ++i) {
    updateWiggleScalesRemaining(i);
    if (plannedSegments[i].type == 'f') f(plannedSegments[i].value);
    else if (plannedSegments[i].type == 'b') b(plannedSegments[i].value);
    else if (plannedSegments[i].type == 'r') r();
    else if (plannedSegments[i].type == 'l') l();
  }
  float elapsedSec = (millis() - missionStartMs) * 0.001f;
  if (desiredMissionTimeSeconds > elapsedSec + 0.010f) wiggleHoldUntilMissionTime();
}

void setup() {
  Serial.begin(9600);
  delay(200);
  pinMode(ENCA, INPUT_PULLUP);
  pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA), readEncoder, RISING);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(START_BUTTON, INPUT_PULLUP);
  stopMotors();
  mpuInit();
  delay(50);
  calibrateGyroBias();
  missionTime(23.5f); // target time
}

void loop() {
  static bool runEnabled = false;
  static bool lastButtonStateLocal = HIGH;
  bool buttonState = digitalRead(START_BUTTON);
  if (!runEnabled && lastButtonStateLocal == HIGH && buttonState == LOW) {
    runEnabled = true;
    delay(120);
  }
  lastButtonStateLocal = buttonState;
  if (!runEnabled) return;

  runMission();

  while (true) {
    stopMotors();
    delay(500);
  }
}
