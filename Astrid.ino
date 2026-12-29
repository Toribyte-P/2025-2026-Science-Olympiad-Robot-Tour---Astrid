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

volatile long pos = 0;
#define WHEEL_DIAMETER_CM 5.0
#define ENCODER_PPR 400

// gyroscope!
#define MPU_ADDR 0x68
const float GYRO_LSB_PER_DEG = 131.0f;

float yawWrapped = 0.0f;     //  used for heading-hold while driving
double yawContinuous = 0.0;  
float gyroBiasZ = 0.0f;
unsigned long lastGyroMillis = 0;

// forward PID
float headingKp = 3.0f;
float headingKd = 0.12f;
const float CORRECTION_SCALE = 2.0f;
int baseSpeed = 150;
float headingLastError = 0.0f;
float headingIntegral = 0.0f;

// turn PID
float turnKp = 3.6f;
float turnKi = 0.02f;
float turnKd = 0.12f;
const float PWM_SCALE = 1.2f;

const int MIN_TURN_PWM = 45;      
const int MAX_TURN_PWM = 160;
const float MIN_PWM_ERROR = 2.0f; 
const float TURN_DEADZONE = 1.17f; // in degrees, the 1.17 was from fudging
const int TURN_SETTLE_COUNT = 5; 
const unsigned long TURN_SETTLE_TIME_MS = 180; 
const unsigned long TURN_TIMEOUT_MS = 6000UL;
const float TURN_SLOWDOWN_START = 30.0f;

// wiggle wiggle wiggle ~ (trumpet sounds)
const int WIGGLE_PWM_FB = 18;           // forward/back 
const float WIGGLE_ERR_THRESH_FB = 1.0f;
const float WIGGLE_FREQ_FB = 2.0f;      // frequency

const int TURN_MIN_WIGGLE = 18;         
const float TURN_WIGGLE_AMP = 6.0f;   
const float TURN_WIGGLE_FREQ = 3.0f;    


unsigned long lastPrint = 0;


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
  Wire.write(0x43 + 4); // 0x47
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

// 500 samples, 5 ms delay
void calibrateGyroBias() {
  Serial.println("calibrating gyro bias...stay still!");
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


void f(float cm) {
  pos = 0;
  headingIntegral = 0.0f;
  headingLastError = 0.0f;

  long targetPulses = cmToPulses(cm);
  if (targetPulses < 0) targetPulses = -targetPulses;

  // lock heading using wrapped yaw
  updateGyroIntegration();
  float targetHeading = yawWrapped;

  unsigned long lastLoop = millis();
  lastPrint = millis();
  Serial.print("f: cm="); Serial.print(cm); Serial.print(" pulses="); Serial.println(targetPulses);

  while (abs(pos) < targetPulses) {
    updateGyroIntegration();

    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.001f;

    float currentHeading = yawWrapped;
    float err = angleErrorWrapped(targetHeading, currentHeading);

    // simple PD (I didn't use for forward to avoid slow drift)
    float derivative = (err - headingLastError) / dt;
    float corr = headingKp * err + headingKd * derivative;
    float corrPWM = corr * CORRECTION_SCALE;

    int leftPWM = constrain((int)round(baseSpeed - corrPWM), 0, 255);
    int rightPWM = constrain((int)round(baseSpeed + corrPWM), 0, 255);

    // to prevent stalling
    if (fabs(err) < WIGGLE_ERR_THRESH_FB) {
      float t = millis() * 0.001f;
      float wave = sinf(2.0f * PI * WIGGLE_FREQ_FB * t); 
      int wig = (int)round((float)WIGGLE_PWM_FB * wave);
      leftPWM = constrain(leftPWM + wig, 0, 255);
      rightPWM = constrain(rightPWM - wig, 0, 255);
    }

    // drive forward
    digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
    analogWrite(ENA, leftPWM);
    analogWrite(ENB, rightPWM);

    headingLastError = err;
    lastLoop = now;

    if (millis() - lastPrint >= 200) {
      Serial.print("pos:"); Serial.print(pos);
      Serial.print(" hdg:"); Serial.print(currentHeading, 2);
      Serial.print(" err:"); Serial.println(err, 2);
      lastPrint = millis();
    }
    delay(5);
  }

  stopMotors();
  delay(200);
  Serial.println("Reached forward distance!");
}

void b(float cm) {
  pos = 0;
  headingIntegral = 0.0f;
  headingLastError = 0.0f;

  long targetPulses = cmToPulses(cm);
  if (targetPulses < 0) targetPulses = -targetPulses;

  // lock heading using wrapped yaw
  updateGyroIntegration();
  float targetHeading = yawWrapped;

  unsigned long lastLoop = millis();
  lastPrint = millis();
  Serial.print("b: cm="); Serial.print(cm); Serial.print(" pulses="); Serial.println(targetPulses);

  while (abs(pos) < targetPulses) {
    updateGyroIntegration();

    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.001f;

    float currentHeading = yawWrapped;
    float err = angleErrorWrapped(targetHeading, currentHeading);

    // invert correction sign when going backwards
    float derivative = (err - headingLastError) / dt;
    float corr = headingKp * err + headingKd * derivative;
    float corrPWM = corr * CORRECTION_SCALE;

    int leftPWM = constrain((int)round(baseSpeed + corrPWM), 0, 255);
    int rightPWM = constrain((int)round(baseSpeed - corrPWM), 0, 255);

    // wiggle wiggle wiggle backwards
    if (fabs(err) < WIGGLE_ERR_THRESH_FB) {
      float t = millis() * 0.001f;
      float wave = sinf(2.0f * PI * WIGGLE_FREQ_FB * t); // -1..1
      int wig = (int)round((float)WIGGLE_PWM_FB * wave);
      // invert wiggle sign for backward so steering remains intuitive
      leftPWM = constrain(leftPWM - wig, 0, 255);
      rightPWM = constrain(rightPWM + wig, 0, 255);
    }

    // drive backward
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    analogWrite(ENA, leftPWM);
    analogWrite(ENB, rightPWM);

    headingLastError = err;
    lastLoop = now;

    if (millis() - lastPrint >= 200) {
      Serial.print("pos:"); Serial.print(pos);
      Serial.print(" hdg:"); Serial.print(currentHeading, 2);
      Serial.print(" err:"); Serial.println(err, 2);
      lastPrint = millis();
    }
    delay(5);
  }

  stopMotors();
  delay(200);
  Serial.println("Reached backward distance!");
}

void turnToDelta(float deltaDeg) {
  // prepare integration baseline
  updateGyroIntegration();
  double startYaw = yawContinuous;      
  double targetYaw = startYaw + (double)deltaDeg;

  // PID state
  float integral = 0.0f;
  float lastError = 0.0f;
  int settleCount = 0;
  unsigned long nearStartTime = 0;
  unsigned long startTime = millis();
  unsigned long lastLoop = millis();

  Serial.print("Turning to (delta) ");
  Serial.println(deltaDeg, 3);

  while (true) {
    updateGyroIntegration();

    double error = targetYaw - yawContinuous; // positive => need to increase yawContinuous
    if (fabs(error) < TURN_DEADZONE) {
      if (nearStartTime == 0) nearStartTime = millis();
      settleCount++;
    } else {
      nearStartTime = 0;
      settleCount = 0;
    }

    if (settleCount >= TURN_SETTLE_COUNT && (millis() - nearStartTime) >= TURN_SETTLE_TIME_MS) {
      Serial.println("Settled inside deadzone -> stopping turn.");
      break;
    }

    if (millis() - startTime > TURN_TIMEOUT_MS) {
      Serial.println("Turn timeout -> aborting.");
      break;
    }

    // PID timing
    unsigned long now = millis();
    float dt = (now - lastLoop) * 0.001f;
    if (dt <= 0) dt = 0.001f;
    lastLoop = now;

    if (fabs(error) < 15.0) {
      integral += (float)error * dt;
      integral = constrain(integral, -100.0f, 100.0f);
    } else {
      integral = 0.0f;
    }

    float derivative = ((float)error - lastError) / dt;
    float out = turnKp * (float)error + turnKi * integral + turnKd * derivative;
    lastError = (float)error;

    // pwm magnitude
    float pwm = fabs(out) * PWM_SCALE;

    double turnedSoFar = fabs(yawContinuous - startYaw);
    if (turnedSoFar >= TURN_SLOWDOWN_START) pwm *= 0.45f;

    if (fabs(error) > MIN_PWM_ERROR) {
      pwm = constrain(pwm, (float)MIN_TURN_PWM, (float)MAX_TURN_PWM);
    } else {
      // small error -> give a small minimal wiggle to keep motors from stalling
      float t = millis() * 0.001f;
      float wave = fabs(sinf(2.0f * PI * TURN_WIGGLE_FREQ * t)); 
      pwm = (float)TURN_MIN_WIGGLE + wave * TURN_WIGGLE_AMP;
      pwm = constrain(pwm, 0.0f, (float)MAX_TURN_PWM);
    }

    int pwmInt = (int)round(pwm);

    if (out > 0.0f) {
      digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
    } else {
      digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
      digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    }

    analogWrite(ENA, pwmInt);
    analogWrite(ENB, pwmInt);
    if (millis() - lastPrint >= 80) {
      Serial.print("yawC:"); Serial.print(yawContinuous, 3);
      Serial.print(" err:"); Serial.print(error, 3);
      Serial.print(" pwm:"); Serial.println(pwmInt);
      lastPrint = millis();
    }

    delay(5);
  }

  stopMotors();
  delay(160); 
  Serial.print("Turn done. final yawContinuous=");
  Serial.println(yawContinuous, 3);
}

void r() { turnToDelta(+90.0f); }
void l() { turnToDelta(-90.0f); }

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

  Serial.println();
  Serial.println("=== Straight + Heading-hold Turns (f,b,r,l) ===");

  mpuInit();
  delay(50);
  calibrateGyroBias();

  Serial.println("Ready. Press start button to run sequence.");
}

void loop() {
  bool buttonState = digitalRead(START_BUTTON);
  static bool runEnabled = false;
  static bool lastButtonStateLocal = HIGH;
  if (!runEnabled && lastButtonStateLocal == HIGH && buttonState == LOW) {
    runEnabled = true;
    Serial.println("Button pressed - starting sequence.");
    delay(120);
  }
  lastButtonStateLocal = buttonState;

  if (!runEnabled) return;

  // sequence
  f(75.0f);
  l();
  f(50.0f);
  r();
  f(50.0f);
  r();
  f(50.0f);

  Serial.println("Sequence complete - stopping.");
  while (true) {
    stopMotors();
    delay(500);
  }
}
