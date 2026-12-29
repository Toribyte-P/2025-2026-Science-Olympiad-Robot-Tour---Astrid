#include <Arduino.h>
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

volatile long pos = 0;

#define WHEEL_DIAMETER_CM 5.0
#define ENCODER_PPR 400
#define TURN_ANGLE_DEG 90
#define WHEELBASE_CM 15.58

// PID constants
float Kp = 2.0, Ki = 0.0, Kd = 0.8;
float error = 0, lastError = 0, integral = 0;

// button
#define START_BUTTON 13
bool runEnabled = false;
unsigned long buttonPressTime = 0;
const unsigned long debounceTime = 50; // ms


void readEncoder() {
  static unsigned long lastTime = 0;
  unsigned long now = micros();

  // ignore pulses suspiciously close together..
  if (now - lastTime < 250) return;
  lastTime = now;

  int b = digitalRead(ENCB);
  if (b == HIGH) pos++;
  else pos--;
}


long cmToPulses(float cm) {
  float pulsesPerCm = (float)ENCODER_PPR / (PI * WHEEL_DIAMETER_CM);
  return (long)(cm * pulsesPerCm);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// left!
void turnLeft(int pwm) {
  pos = 0;
  integral = 0;
  lastError = 0;

  float arcLength = PI * WHEELBASE_CM * TURN_ANGLE_DEG / 360.0;
  long target = cmToPulses(arcLength);

  while (true) {
    error = target - pos;
    integral += error;
    float derivative = error - lastError;

    float output = Kp * error + Ki * integral + Kd * derivative;
    output = constrain(output, 0, 255);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

    analogWrite(ENA, output);
    analogWrite(ENB, output);
    lastError = error;

    if (abs(error) < 5) {
      stopMotors();
      Serial.println("Turn complete!");
      break;
    }
  }
}

// back!
void backwardT(float TargetD) {
  pos = 0;
  integral = 0;
  lastError = 0;

  long target = cmToPulses(TargetD);

  while (true) {
    error = target - pos;
    integral += error;
    float derivative = error - lastError;

    float output = Kp * error + Ki * integral + Kd * derivative;
    output = constrain(output, 0, 255);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

    analogWrite(ENA, output);
    analogWrite(ENB, output);
    lastError = error;

    if (abs(error) < 5) {
      stopMotors();
      Serial.println("Reached backward distance!");
      break;
    }
  }
}

// forward!
void forwardT(float TargetD) {
  pos = 0;
  integral = 0;
  lastError = 0;

  long target = cmToPulses(TargetD);

  while (true) {
    error = target - pos;
    integral += error;
    float derivative = error - lastError;

    float output = Kp * error + Ki * integral + Kd * derivative;
    output = constrain(output, 0, 255);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);

    analogWrite(ENA, output);
    analogWrite(ENB, output);
    lastError = error;

    if (abs(error) < 5) {
      stopMotors();
      Serial.println("Reached forward distance!");
      break;
    }
  }
}


void setup() {
  Serial.begin(9600);
  pinMode(ENCA, INPUT_PULLUP);
  pinMode(ENCB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA), readEncoder, RISING);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(START_BUTTON, INPUT_PULLUP);
  Serial.println("start Astrid!");
}


void loop() {
  // waiting for press
  if (!runEnabled) {
    if (digitalRead(START_BUTTON) == LOW) {
      if (buttonPressTime == 0) buttonPressTime = millis();
      if (millis() - buttonPressTime > debounceTime) {
        runEnabled = true;
        Serial.println("Button pressed! Starting robot...");
      }
    } else {
      buttonPressTime = 0;
    }
    return;
  }

  // run sequnce
  forwardT(30.0);

  // make sure to stop
  while (true) {
    stopMotors();
    delay(1000000000000000);
  }
}
