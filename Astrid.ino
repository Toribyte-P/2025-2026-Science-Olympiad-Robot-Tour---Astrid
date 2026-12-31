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
double yawContinuous = 0.0; // continuous integrated yaw for turns
float gyroBiasZ = 0.0f;
unsigned long lastGyroMillis = 0;

// heading PID
float headingKp = 10.5f; // strong P
float headingKi = 0.02f; // small integral for steady drift
float headingKd = 0.8f;
const float CORRECTION_SCALE = 8.0f;
int baseSpeedNominal = 30; // anchor PWM
float headingLastError = 0.0f;
float integralH = 0.0f;

// PWM limits
const int MIN_DRIVE_PWM = 35;
const int MAX_DRIVE_PWM = 200;

// turn PID
float turnKp = 2.5f;
float turnKi = 0.01f;
float turnKd = 0.15f;
const int MIN_TURN_PWM = 25;
const int MAX_TURN_PWM = 45;
const float TURN_DEADZONE = 0.8f;
const unsigned long TURN_TIMEOUT_MS = 6000UL;

// wiggle
float wigAmpStraightBasePWM = 90.0f;
float wigFreqHz = 3.5f;

// timing and distance
float linearSpeedAtBaseSpeedCmPerS = 6.5f; // calibrated linear speed
float totalMissionDistanceCm = 0.0f;
float distanceFinishedSoFarCm = 0.0f;
unsigned long missionStartMs = 0;
float desiredMissionTimeSeconds = 0.0f;
unsigned long lastPrint = 0;
float currentMultiplier = 1.0f;

struct Segment {
  char type; // 'f','b','r','l'
  float value;
};

Segment plannedSegments[] = {
  {'f', 61.0f},
  {'r', 90.0f},
  {'f', 61.0f},
  {'b', 61.0f},
  {'l', 90.0f},
  {'f', 61.0f},
  {'r', 90.0f},
  {'f', 61.0f},
  {'b', 61.0f},
  {'r', 90.0f},
  {'r', 90.0f}
};
const int numPlannedSegments = sizeof(plannedSegments)/sizeof(plannedSegments[0]);


void calculateTotalMissionDistance() {
  totalMissionDistanceCm = 0;
  for (int i = 0; i < numPlannedSegments; ++i) {
    if (plannedSegments[i].type == 'f' || plannedSegments[i].type == 'b') {
      totalMissionDistanceCm += plannedSegments[i].value;
    }
  }
}

int getDynamicBaseSpeed(long currentPos) {
  unsigned long now = millis();
  float timeElapsed = (now - missionStartMs) * 0.001f;
  float timeRemaining = desiredMissionTimeSeconds - timeElapsed;

  float currentSegmentProgressCm = abs(currentPos) * (PI * WHEEL_DIAMETER_CM / ENCODER_PPR);
  float totalTraveled = distanceFinishedSoFarCm + currentSegmentProgressCm;
  float distanceRemaining = totalMissionDistanceCm - totalTraveled;

  // safeguard if time is up or distance is done
  if (timeRemaining <= 0.2f || distanceRemaining <= 0.0f) {
    currentMultiplier = 0.5f;
    return MIN_DRIVE_PWM;
  }

  // calculate required velocity and PWM multiplier
  float vReq = distanceRemaining / timeRemaining;
  currentMultiplier = vReq / linearSpeedAtBaseSpeedCmPerS;
  int dynamicPWM = (int)(baseSpeedNominal * currentMultiplier);

  if (now - lastPrint > 500) {
    Serial.print("T-Minus: "); Serial.print(timeRemaining, 1);
    Serial.print("s | PWM: "); Serial.println(dynamicPWM);
    lastPrint = now;
  }

  return constrain(dynamicPWM, MIN_DRIVE_PWM, MAX_DRIVE_PWM);
}

// helpers
void readEncoder() {
  int b = digitalRead(ENCB);
  pos += (b > 0) ? 1 : -1;
}

long cmToPulses(float cm) {
  return (long)(cm * (ENCODER_PPR / (PI * WHEEL_DIAMETER_CM)));
}

void stopMotors() {
  analogWrite(ENA, 0); analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void updateGyroIntegration() {
  unsigned long now = millis();
  float dt = (now - lastGyroMillis) * 0.001f;
  if (dt <= 0) dt = 0.001f;
  int16_t gzRaw;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)2);
  gzRaw = (Wire.read() << 8) | Wire.read();
  float gzCorrected = (gzRaw / GYRO_LSB_PER_DEG) - gyroBiasZ;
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

void f(float cm) {
  pos = 0;
  headingLastError = 0.0f;
  integralH = 0.0f;
  long target = cmToPulses(cm);
  updateGyroIntegration();
  float targetHeading = yawWrapped;
  unsigned long lastLoop = millis();

  while (abs(pos) < target) {
    updateGyroIntegration();
    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    lastLoop = now;

    int currentBaseSpeed = getDynamicBaseSpeed(pos);
    float err = angleErrorWrapped(targetHeading, yawWrapped);

    // straight PID
    integralH += err * dt;
    float derivative = (err - headingLastError) / dt;
    float corrPWM = (headingKp * err + headingKi * integralH + headingKd * derivative) * CORRECTION_SCALE;

    // scaled wiggle
    float wigReduction = 1.0f - min(fabs(err) / 15.0f, 1.0f);
    float scaledWig = wigAmpStraightBasePWM * currentMultiplier * wigReduction;
    float wig = sinf((float)now * 0.001f * wigFreqHz * 2.0f * PI) * scaledWig;

    int leftPWM  = constrain((int)round(currentBaseSpeed - corrPWM + wig), MIN_DRIVE_PWM, MAX_DRIVE_PWM);
    int rightPWM = constrain((int)round(currentBaseSpeed + corrPWM - wig), MIN_DRIVE_PWM, MAX_DRIVE_PWM);

    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); // forward
    digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); // forward
    analogWrite(ENA, leftPWM);
    analogWrite(ENB, rightPWM);

    headingLastError = err;
    delay(7);
  }
  stopMotors();
  delay(200);
}

void turnToDelta(float deltaDeg) {
  unsigned long turnStartTime = millis();
  updateGyroIntegration();
  double targetYaw = yawContinuous + (double)deltaDeg;
  float integral = 0.0f, lastError = 0.0f;
  unsigned long startTimeTurn = millis(), lastLoop = millis();

  while (true) {
    updateGyroIntegration();
    double error = targetYaw - yawContinuous;
    if (millis() - startTimeTurn > TURN_TIMEOUT_MS) break;

    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    lastLoop = now;

    if (fabs(error) < 15.0f) integral += (float)error * dt;
    float derivative = ((float)error - lastError) / dt;
    float out = turnKp * (float)error + turnKi * integral + turnKd * derivative;
    lastError = (float)error;

    float pwm = constrain(fabs(out), (float)MIN_TURN_PWM, (float)MAX_TURN_PWM);

    if (out > 0.0f) {
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
    } else {
      digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    }
    analogWrite(ENA, (int)pwm);
    analogWrite(ENB, (int)pwm);

    if (fabs(error) < TURN_DEADZONE) break;
    delay(7);
  }

  // short opposite pulse to curb spin momentum
  if (deltaDeg > 0) {
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  }
  analogWrite(ENA, 50); analogWrite(ENB, 50);
  delay(40);

  stopMotors();
  missionStartMs += (millis() - turnStartTime);
  delay(200);
}


void missionTime(float seconds) { desiredMissionTimeSeconds = max(seconds, 0.05f); }

void runMission() {
  Serial.println("--- MISSION START ---");
  missionStartMs = millis();
  distanceFinishedSoFarCm = 0;
  for (int i = 0; i < numPlannedSegments; ++i) {
    if (plannedSegments[i].type == 'f') f(plannedSegments[i].value);
    else if (plannedSegments[i].type == 'l') turnToDelta(90.0f);
    else if (plannedSegments[i].type == 'r') turnToDelta(-90.0f);
  }
  Serial.print("TOTAL TIME: "); Serial.println((millis() - missionStartMs) * 0.001f);
}


void setup() {
  Serial.begin(9600);
  pinMode(ENCA, INPUT_PULLUP); pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA), readEncoder, RISING);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(START_BUTTON, INPUT_PULLUP);
  Wire.begin();
  delay(50);
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();

  // calibrate gyro bias
  long sumRaw = 0;
  for (int i = 0; i < 400; ++i) {
    Wire.beginTransmission(MPU_ADDR); Wire.write(0x47); Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, (uint8_t)2);
    sumRaw += (int16_t)((Wire.read() << 8) | Wire.read());
    delay(4);
  }
  gyroBiasZ = ((float)sumRaw / 400.0f) / GYRO_LSB_PER_DEG;

  calculateTotalMissionDistance();
  missionTime(60.0f);
}

void loop() {
  if (digitalRead(START_BUTTON) == LOW) {
    delay(200);
    runMission();
    while(1) stopMotors();
  }
}
