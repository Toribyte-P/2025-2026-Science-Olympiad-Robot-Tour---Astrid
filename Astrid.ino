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

float yawWrapped = 0;
double yawContinuous = 0; // continuous integrated yaw for turns
float gyroBiasZ = 0;
unsigned long lastGyroMillis = 0;

// heading PID
float headingKp = 9.81f; // strong P
float headingKd = 0.6f;
const float CORRECTION_SCALE = 3.0f;
float headingLastError = 0;

// speed / time PID
float nominalBaseSpeed = 40;
float baseSpeed = 40; // << lower PWM => slower

float timeKp = 1.2f;
float timeKi = 0.35f;
float timeKd = 0.15f;

float timeIntegral = 0;
float lastTimeError = 0;

float minSpeed = 32;
float maxSpeed = 58;

// mission timing
float missionTimeSec = 23.5f;
unsigned long missionStartMs = 0;

// PWM limits
const int MIN_DRIVE_PWM = 50;
const int MAX_DRIVE_PWM = 200;

// wiggle
float wigAmpStraightBasePWM = 100;
float wigAmpTurnBasePWM = 130;
float wigFreqHz = 3.5f;

// planned segments
struct Segment { char type; float value; };

Segment plannedSegments[] = {
  {'f',58},{'r',90},{'f',58},{'l',90},
  {'f',58},{'l',90},{'f',121}
};
const int numPlannedSegments = sizeof(plannedSegments)/sizeof(plannedSegments[0]);

// helpers
void readEncoder() {
  pos += digitalRead(ENCB) ? 1 : -1;
}

long cmToPulses(float cm) {
  return (long)(cm * (ENCODER_PPR / (PI * WHEEL_DIAMETER_CM)));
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
  Wire.write(0x47); 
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

// time PID
void updateTimePID() {
  float elapsed=(millis()-missionStartMs)*0.001f;
  float expected = elapsed * (missionTimeSec / missionTimeSec);
  float error = expected - elapsed;

  timeIntegral += error * 0.02f;
  timeIntegral = constrain(timeIntegral,-2,2);

  float derivative = (error - lastTimeError)/0.02f;
  lastTimeError = error;

  float correction = timeKp*error + timeKi*timeIntegral + timeKd*derivative;

  baseSpeed = constrain(nominalBaseSpeed + correction, minSpeed, maxSpeed);
}

// motion functions
float angleErr(float t,float c){
  float e=t-c;
  while(e>180)e-=360;
  while(e<-180)e+=360;
  return e;
}

void f(float cm) {
  pos=0;
  updateGyro();
  float targetHeading=yawWrapped;
  unsigned long last=millis();

  while(abs(pos)<cmToPulses(cm)){
    updateGyro();
    updateTimePID();

    float dt=(millis()-last)*0.001f;
    last=millis();

    float err=angleErr(targetHeading,yawWrapped);
    float d=(err-headingLastError)/dt;
    float corr=(headingKp*err+headingKd*d)*CORRECTION_SCALE;

    float wig=sin(millis()*0.001f*wigFreqHz*TWO_PI)*wigAmpStraightBasePWM;

    int l=constrain(baseSpeed-corr+wig,MIN_DRIVE_PWM,MAX_DRIVE_PWM);
    int r=constrain(baseSpeed+corr-wig,MIN_DRIVE_PWM,MAX_DRIVE_PWM);

    digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH);
    digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH);
    analogWrite(ENA,l); analogWrite(ENB,r);

    headingLastError=err;
    delay(7);
  }
  stopMotors(); delay(200);
}

void turn(float deg){
  updateGyro();
  double start=yawContinuous;
  while(fabs(yawContinuous-start)<fabs(deg)){
    updateGyro();
    updateTimePID();

    int pwm=constrain(baseSpeed,50,120);
    if(deg>0){
      digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);
      digitalWrite(IN3,LOW); digitalWrite(IN4,HIGH);
    }else{
      digitalWrite(IN1,LOW); digitalWrite(IN2,HIGH);
      digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);
    }
    analogWrite(ENA,pwm);
    analogWrite(ENB,pwm);
    delay(7);
  }
  stopMotors(); delay(200);
}

void l(){turn(90);}
void r(){turn(-90);}

// mission execution
void runMission(){
  missionStartMs=millis();
  for(int i=0;i<numPlannedSegments;i++){
    if(plannedSegments[i].type=='f')f(plannedSegments[i].value);
    if(plannedSegments[i].type=='l')l();
    if(plannedSegments[i].type=='r')r();
  }
}

// setup and loop
void setup(){
  Serial.begin(9600);
  pinMode(ENCA,INPUT_PULLUP);
  pinMode(ENCB,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCA),readEncoder,RISING);

  pinMode(ENA,OUTPUT); pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(ENB,OUTPUT); pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  pinMode(START_BUTTON,INPUT_PULLUP);

  stopMotors();
  mpuInit();
  calibrateGyroBias();
}

void loop(){
  static bool go=false;
  if(!go && digitalRead(START_BUTTON)==LOW){
    go=true; delay(300);
    runMission();
  }
}
