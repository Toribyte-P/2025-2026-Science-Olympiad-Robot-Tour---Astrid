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
#define WHEELBASE_CM 16

// PID constants
float Kp = 2.0, Ki = 0, Kd = 0.8;
float error = 0, lastError = 0, integral = 0;

// button
#define START_BUTTON 13
bool runEnabled = false;
unsigned long buttonPressTime = 0;
const unsigned long debounceTime = 50;

void readEncoder() {
  int b = digitalRead(ENCB);
  if (b > 0) pos++;
  else pos--;
}

long cmToPulses(float cm) {
  return (long)(cm * (ENCODER_PPR / (PI * WHEEL_DIAMETER_CM)));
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
void turnLeft(float turnAngle) {
  pos = 0;
  float arcLength = PI * WHEELBASE_CM * turnAngle / 360.0;
  long target = cmToPulses(arcLength);

  while (true) {
    error = target - pos;
    integral += error;
    float derivative = error - lastError;
    float output = constrain(Kp * error + Ki * integral + Kd * derivative, 0, 255);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

    analogWrite(ENA, output);
    analogWrite(ENB, output);

    lastError = error;
    if (abs(error) < 5) {
      stopMotors();
      delay(500);
      Serial.println("Turn complete!");
      break;
    }
  }
}

// right!
void turnRight(float turnAngle) {
  pos = 0;
  float arcLength = PI * WHEELBASE_CM * turnAngle / 360.0;
  long target = cmToPulses(arcLength);

  while (true) {
    error = target + pos;
    integral += error;
    float derivative = error - lastError;
    float output = constrain(Kp * error + Ki * integral + Kd * derivative, 0, 255);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);

    analogWrite(ENA, output);
    analogWrite(ENB, output);

    lastError = error;
    if (abs(error) < 5) {
      stopMotors();
      delay(500);
      Serial.println("Turn complete!");
      break;
    }
  }
}

// back!
void backwardT(float TargetD) {
  pos = 0;
  long target = cmToPulses(TargetD);

  while (true) {
    error = target - pos;
    integral += error;
    float derivative = error - lastError;
    float output = constrain(Kp * error + Ki * integral + Kd * derivative, 0, 255);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

    analogWrite(ENA, output);
    analogWrite(ENB, output);

    lastError = error;
    if (abs(error) < 5) {
      stopMotors();
      delay(500);
      Serial.println("Reached backward distance!");
      break;
    }
  }
}

// forward!
void forwardT(float TargetD) {
  pos = 0;
  long target = cmToPulses(TargetD);

  while (true) {
    error = target + pos;
    integral += error;
    float derivative = error - lastError;
    float output = constrain(Kp * error + Ki * integral + Kd * derivative, 0, 255);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);

    analogWrite(ENA, output);
    analogWrite(ENB, output);

    lastError = error;
    if (abs(error) < 5) {
      stopMotors();
      delay(500);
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

  // Button
  pinMode(START_BUTTON, INPUT_PULLUP);

  stopMotors();
  Serial.println("Waiting for button press...");
}


void loop() {

// waiting for press
    if (digitalRead(START_BUTTON) == LOW) {  // button pressed
      if (buttonPressTime == 0) buttonPressTime = millis();

      if (millis() - buttonPressTime >= debounceTime) {
        runEnabled = true;
        Serial.println("Button pressed! Running robot.");
      }
    } else {
      buttonPressTime = 0;
    }
    return;
  }

// sequence
  forwardT(150);

  while (true) {
    stopMotors();
  }
}
