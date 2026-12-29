#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#define ENCA 2
#define ENCB 3
#define ENA  10
#define IN1  9
#define IN2  8
#define ENB  5
#define IN3  7
#define IN4  6

#define SWITCHY 13        
bool runEnabled = false;
unsigned long blockTime = 0;
const unsigned long debounceTime = 100;

volatile long encoderPos = 0;
volatile uint8_t lastState = 0;

const int baseSpeed = 120;

// gyroscope!! (IMU)
Adafruit_MPU6050 mpu;
float heading = 0.0;
float gyroZ_offset = 0.105;

// wheel
const float WheelR = 2.54;
const float Wheelbase = 16;
const float TICKS_PER_REV = 400.0;
const float cm_per_tick = (2.0 * PI * WheelR) / TICKS_PER_REV;


// filter
const float alpha = 0.99;

// PID
float kp = 1.0;
float ki = 0.2;
float herror_sum = 0;


unsigned long lastTime = 0;

void ISR_encoder() {
  uint8_t a = digitalRead(ENCA);
  uint8_t b = digitalRead(ENCB);
  uint8_t state = (a << 1) | b;

  if ((lastState == 0b00 && state == 0b01) ||
      (lastState == 0b01 && state == 0b11) ||
      (lastState == 0b11 && state == 0b10) ||
      (lastState == 0b10 && state == 0b00))
    encoderPos++;
  else
    encoderPos--;

  lastState = state;
}


void setMotor(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM,  0, 255);
  rightPWM = constrain(rightPWM, 0, 255);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, leftPWM);
  analogWrite(ENB, rightPWM);
}


void run(float targetDistance) {
  long lastEnc = 0;
  float TS = 0;
  float TH_enc = 0;
  float targetH = 0;

  herror_sum = 0;
  heading = 0;

  noInterrupts();
  encoderPos = 0;
  interrupts();

  lastTime = micros();

  while (true) {
    long curEnc;
    noInterrupts();
    curEnc = encoderPos;
    interrupts();

    long dTicks = curEnc - lastEnc;
    lastEnc = curEnc;

    float dS = dTicks *cm_per_tick;
    TS += dS;

    unsigned long now = micros();
    float dt = (now - lastTime) * 1e-6;
    lastTime = now;
    if (dt < 0.001) dt = 0.001;
    if (dt > 0.05) dt = 0.05;

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    heading += (g.gyro.z - gyroZ_offset) * dt;

    float TH = alpha * heading + (1 - alpha) * TH_enc;

    // heading PID
    float error = targetH - TH;
    herror_sum += error * dt;
    float correction = kp * error + ki * herror_sum;

    setMotor(baseSpeed - correction, baseSpeed + correction);

    if (TS >= targetDistance) {
      setMotor(0, 0);
      Serial.println("STOP");
      return;
    }
  }
}



void setup() {
  Serial.begin(9600);
  Wire.begin();
  pinMode(ENCA, INPUT_PULLUP);
  pinMode(ENCB, INPUT_PULLUP);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(SWITCHY, INPUT_PULLUP);
  Serial.println("switchy?!");

  if (!mpu.begin()) {
    Serial.println("MPU not found");
    while (1);
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  lastState = (digitalRead(ENCA) << 1) | digitalRead(ENCB);

  attachInterrupt(digitalPinToInterrupt(ENCA), ISR_encoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCB), ISR_encoder, CHANGE);

  Serial.println("Ready");
}

void loop() {
  if (!runEnabled) {
    if (digitalRead(SWITCHY) == LOW) {  
      if (blockTime == 0) blockTime = millis();
      if (millis() - blockTime >= debounceTime) {
        runEnabled = true;
        Serial.println("Switch triggered! ASTRID THROWING AN AXE!");
      }
    } else {
      blockTime = 0;   
    }
    return;   
  }

  delay(500);
  run(15);
}