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
#define CM_PER_PULSE (PI * WHEEL_DIAMETER_CM / ENCODER_PPR)

// gyroscope!
#define MPU_ADDR 0x68
const float GYRO_LSB_PER_DEG = 131.0f;

float yawWrapped = 0;
double yawContinuous = 0; // continuous integrated yaw for turns
float gyroBiasZ = 0;
unsigned long lastGyroMillis = 0;

// heading PID
float headingKp = 9.81f; // strong P
float headingKd = 0.5f;
const float CORRECTION_SCALE = 3.0f;
float headingLastError = 0;

// velocity targets
float TARGET_LINEAR_CM_S = 6.0f;
float TARGET_TURN_DEG_S  = 65.0f;

// PWM limits
const int MIN_DRIVE_PWM = 45;
const int MAX_DRIVE_PWM = 160;

// wiggle
float wigAmpStraightPWM = 90;
float wigAmpTurnPWM = 110;
float wigFreqHz = 3.5f;

// planned segments
struct Segment { char type; float value; };
float torr = 39.0f;
Segment plannedSegments[] = {
  {'f', 58.0f},
  {'l', 90.0f},
  {'f', 25.0f},
  {'f', 25.0f},
  {'r', 90.0f},
  {'f', 58.0f},
  {'l', 90.0f},
  {'f', 58.0f},
  {'l', 90.0f},
  {'f', 121.0f},
};
const int numSegments = sizeof(plannedSegments)/sizeof(plannedSegments[0]);

// helpers
void readEncoder() {
  pos += digitalRead(ENCB) ? 1 : -1;
}

long cmToPulses(float cm) {
  return (long)(cm / CM_PER_PULSE);
}

void stopMotors() {
  analogWrite(ENA,0); analogWrite(ENB,0);
  digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
}

// MPU6050 helpers
void mpuWrite(byte r, byte v) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(r); Wire.write(v);
  Wire.endTransmission();
}

int16_t readRawGyroZ() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47); // GYRO_ZOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR,2);
  while(Wire.available()<2);
  return (Wire.read()<<8)|Wire.read();
}

void mpuInit() {
  Wire.begin();
  mpuWrite(0x6B,0); // wake
  mpuWrite(0x1B,0); // gyro config
}

void calibrateGyroBias() {
  long sum=0;
  for(int i=0;i<500;i++){ sum+=readRawGyroZ(); delay(5); }
  gyroBiasZ = (sum/500.0f)/GYRO_LSB_PER_DEG;
  yawWrapped=0; yawContinuous=0;
  lastGyroMillis=millis();
}

void updateGyro() {
  unsigned long now=millis();
  float dt=(now-lastGyroMillis)*0.001f;
  if(dt<=0)dt=0.001f;
  float gz=readRawGyroZ()/GYRO_LSB_PER_DEG-gyroBiasZ;
  yawContinuous+=gz*dt;
  yawWrapped+=gz*dt;
  if(yawWrapped>180)yawWrapped-=360;
  if(yawWrapped<-180)yawWrapped+=360;
  lastGyroMillis=now;
}

// motion functions
float angleErr(float t,float c){
  float e=t-c;
  while(e>180)e-=360;
  while(e<-180)e+=360;
  return e;
}

// forward motion with velocity control
void f(float cm) {
  pos=0;
  updateGyro();
  float targetHeading=yawWrapped;
  unsigned long last=millis();
  float pwm=70;

  while(abs(pos)<cmToPulses(cm)){
    updateGyro();

    unsigned long now=millis();
    float dt=(now-last)*0.001f;
    last=now;

    float cmMoved = abs(pos) * CM_PER_PULSE;
    float speed = cmMoved / max(0.001f, dt);

    // velocity P-control
    float velError = TARGET_LINEAR_CM_S - speed;
    pwm += velError * 6.0f;

    pwm = constrain(pwm, MIN_DRIVE_PWM, MAX_DRIVE_PWM);

    float err=angleErr(targetHeading,yawWrapped);
    float d=(err-headingLastError)/dt;
    float corr=(headingKp*err+headingKd*d)*CORRECTION_SCALE;

    float wig=sin(millis()*0.001f*wigFreqHz*TWO_PI)*wigAmpStraightPWM;

    int l=pwm-corr+wig;
    int r=pwm+corr-wig;

    digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH); // forward
    digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH); // forward
    analogWrite(ENA,constrain(l,MIN_DRIVE_PWM,MAX_DRIVE_PWM));
    analogWrite(ENB,constrain(r,MIN_DRIVE_PWM,MAX_DRIVE_PWM));

    headingLastError=err;
    delay(7);
  }
  stopMotors(); delay(150);
}

// turn motion with rate control
void turn(float deg){
  updateGyro();
  double start=yawContinuous;
  float pwm=65;
  unsigned long last=millis();

  while(fabs(yawContinuous-start)<fabs(deg)){
    updateGyro();
    unsigned long now=millis();
    float dt=(now-last)*0.001f;
    last=now;

    float rate = abs((yawContinuous-start)/max(0.001f,dt));
    float err = TARGET_TURN_DEG_S - rate;

    pwm += err * 2.2f;
    pwm = constrain(pwm, 45, 110);

    if(deg>0){
      digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
      digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH);
    }else{
      digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH);
      digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
    }

    analogWrite(ENA,pwm);
    analogWrite(ENB,