/*
  Uno R3 + BNO055: stream IMU data for calibration (imu_calibration.py).
  Flash this instead of force_sensor.ino while calibrating, then flash
  force_sensor.ino back.

  50 Hz, 115200 baud, one line per sample:
      t_ms,ax,ay,az,gx,gy,gz,lx,ly,lz,cal_sys,cal_gyro,cal_acc,cal_mag
  a = accelerometer, g = gravity (fusion), l = linear acceleration (fusion),
  all in m/s^2 in the BNO055 frame. cal_* = BNO055 calibration status 0..3.
  Lines starting with '#' are messages, not data.

  Same mode (IMUPLUS) as force_sensor.ino, so the data matches operation.
*/
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

#define BNO_ADDR 0x28
const unsigned long PERIOD_MS = 20;  // 50 Hz: fits 115200 baud with margin

Adafruit_BNO055 bno(55, BNO_ADDR, &Wire);

void printVec(Adafruit_BNO055::adafruit_vector_type_t type) {
  imu::Vector<3> v = bno.getVector(type);
  for (int i = 0; i < 3; i++) {
    Serial.print(',');
    Serial.print(v[i], 3);
  }
}

void setup() {
  Serial.begin(115200);
  if (!bno.begin(OPERATION_MODE_IMUPLUS)) {
    Serial.println("# BNO055 not found");
    while (true) {}
  }
  delay(500);
  Serial.println("# ready");
}

void loop() {
  static unsigned long next = 0;
  unsigned long now = millis();
  if ((long)(now - next) < 0) return;
  next = now + PERIOD_MS;

  uint8_t sys, gyro, acc, mag;
  bno.getCalibration(&sys, &gyro, &acc, &mag);
  Serial.print(now);
  printVec(Adafruit_BNO055::VECTOR_ACCELEROMETER);
  printVec(Adafruit_BNO055::VECTOR_GRAVITY);
  printVec(Adafruit_BNO055::VECTOR_LINEARACCEL);
  Serial.print(','); Serial.print(sys);
  Serial.print(','); Serial.print(gyro);
  Serial.print(','); Serial.print(acc);
  Serial.print(','); Serial.println(mag);
}
