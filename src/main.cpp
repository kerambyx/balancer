#include <Arduino.h>
#include <Wire.h>

#define IMU_ADDR 0x68
#define SDA_PIN 21
#define SCL_PIN 22

struct Motor {
  int in1;
  int in2;
};

#define IN1 12
#define IN2 13
#define IN3 14
#define IN4 27

Motor MotorA{IN1, IN2};
Motor MotorB{IN3, IN4};

struct IMU_Raw {
  int16_t ax, ay, az;
  int16_t temp;
  int16_t gx, gy, gz;
};

void setMotor(Motor m, int16_t speed);

float getPitch(float ax, float ay, float az);

float getRoll(float ax, float ay, float az);

bool imuConnect() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  // wake device: PWR_MGMT_1 register, clear sleep bit
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;

  // verify identity
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x75);  // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(IMU_ADDR, 1, true);
  if (Wire.available() < 1) return false;
  uint8_t whoAmI = Wire.read();

  Serial.print("WHO_AM_I: 0x");
  Serial.println(whoAmI, HEX);

  return true;  // proceed regardless of exact WHO_AM_I match, since board identity is uncertain
}

bool imuRead(IMU_Raw& out) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(IMU_ADDR, 14, true);
  if (Wire.available() < 14) return false;

  out.ax = (Wire.read() << 8) | Wire.read();
  out.ay = (Wire.read() << 8) | Wire.read();
  out.az = (Wire.read() << 8) | Wire.read();
  out.temp = (Wire.read() << 8) | Wire.read();
  out.gx = (Wire.read() << 8) | Wire.read();
  out.gy = (Wire.read() << 8) | Wire.read();
  out.gz = (Wire.read() << 8) | Wire.read();

  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1500);

  pinMode(MotorA.in1, OUTPUT);
  pinMode(MotorA.in2, OUTPUT);
  pinMode(MotorB.in1, OUTPUT);
  pinMode(MotorB.in2, OUTPUT);

  if (!imuConnect()) {
    Serial.println("ERR: IMU connection failed");
    while (1) {
      delay(10);
    }
  }
  Serial.println("IMU connected");
}

void loop() {
  IMU_Raw data;
  if (imuRead(data)) {
    // treated data

    float ax = data.ax * 9.81 / 16384.0;
    float ay = data.ay * 9.81 / 16384.0;
    float az = data.az * 9.81 / 16384.0;
    float gx = data.gx / 131.0;
    float gy = data.gy / 131.0;
    float gz = data.gz / 131.0;

    // if (ax > 0) Serial.print(" ");
    // Serial.print(ax); Serial.print(", ");
    // if (ay > 0) Serial.print(" ");
    // Serial.print(ay); Serial.print(", ");
    // if (az > 0) Serial.print(" ");
    // Serial.print(az); Serial.println();

    // if (gx > 0) Serial.print(" ");
    // Serial.print(gx); Serial.print(", ");
    // if (gy > 0) Serial.print(" ");
    // Serial.print(gy); Serial.print(", ");
    // if (gz > 0) Serial.print(" ");
    // Serial.print(gz); Serial.println();

    float pitch = getPitch(ax, ay, az);
    float roll = getRoll(ax, ay, az);

    Serial.print("Pitch: ");
    if (pitch > 0) Serial.print(" ");
    Serial.print(pitch);
    Serial.print(", ");

    Serial.print("Roll: ");
    if (roll > 0) Serial.print(" ");
    Serial.print(roll);
    Serial.println();

  } else {
    Serial.println("Bus read failed");
  }
  delay(10);
}

void setMotor(Motor m, int16_t speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(m.in2, LOW);
    analogWrite(m.in1, speed);  // forward
  } else if (speed < 0) {
    digitalWrite(m.in1, LOW);
    analogWrite(m.in2, -speed);  // reverse
  } else {
    digitalWrite(m.in1, HIGH);  // brake
    digitalWrite(m.in2, HIGH);
  }
}

float getRoll(float ax, float ay, float az) {
  return (180.0 / PI) * atan2(ay, sqrt(ax * ax + az * az));
}

float getPitch(float ax, float ay, float az) {
  return (180.0 / PI) * atan2(ax, sqrt(ay * ay + az * az));
}