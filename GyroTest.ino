#include <Wire.h>

#define MPU_ADDR 0x68
#define GYRO_SCALE 131.0

float yaw = 0.0; // integrated yaw angle
float gyroZ_bias = 0.0; // deg/s
unsigned long lastTime = 0;

// mpu read
int16_t readGyroZRaw() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);  // GYRO_ZOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 2, true);

  return (Wire.read() << 8) | Wire.read();
}

void calibrateGyro() {
  Serial.println("calibrating gyro~");
  Serial.println("KEEP ROBOT STILL");

  const int samples = 500;
  long sum = 0;

  for (int i = 0; i < samples; i++) {
    sum += readGyroZRaw();
    delay(5);
  }

  gyroZ_bias = (sum / (float)samples) / GYRO_SCALE;

  Serial.print("gyro Z bias (deg/sec): ");
  Serial.println(gyroZ_bias, 6);
  Serial.println("calibration complete\n");
}


void setup() {
  Serial.begin(9600);
  Wire.begin();

  // wak mpu6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);      
  Wire.write(0x00);      // WAKE UPP
  Wire.endTransmission();

  delay(200);
  calibrateGyro();

  yaw = 0.0;
  lastTime = millis();

  Serial.println("yaw test running...");
  Serial.println("rotate robot body by hand, like a shark swimming in water");
  Serial.println("yaw (degrees):");
}

void loop() {
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;
  int16_t gyroZ_raw = readGyroZRaw();

  float gyroZ_dps = (gyroZ_raw / GYRO_SCALE) - gyroZ_bias;
  yaw += gyroZ_dps * dt; // integrate yaw

  Serial.println(yaw);
  delay(20);  // ~50 Hz update
}
