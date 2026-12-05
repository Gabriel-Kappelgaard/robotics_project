/*
  Uno R3: HX711 strain gauge + BNO055.
  Streams the force on the gauge, with the load's own weight and inertia
  removed (corrected), and as measured (raw), in newtons, 2 decimals (115200 baud):
      corrected_N,raw_N          (at the HX711 rate, ~10 Hz)
  and, in between, the BNO055 accelerometer in m/s^2 (docs/C2_imu_calibration):
      ax,ay,az                   (every ACC_PERIOD_MS, 100 Hz)
  and the HC-SR04 echo time in microseconds, there and back (docs/C5_distance_sensor):
      echo_us                    (every DIST_PERIOD_MS, 20 Hz; nothing if no echo)
  The bridge tells them apart by the number of fields.
  Signed: pushing along the gauge is positive, pulling (e.g. the weight of
  a hanging load) is negative; a sideways hit on the rod bends the gauge
  and can read either way. waypoints compares the size to its thresholds.

  Zero: fixed, calibrated (F_OFFSET, docs/C6_remove_tare); no tare.
  Corrected field: NOT USED. The bridge ignores it and does the inertial
  correction itself (raw + m * a_y, filtered and delayed; docs/S1_fusion_demo).
  The sketch's own value (raw - m * a_y, BNO055 gravity + linear acceleration)
  has the wrong sign (docs/C2_imu_calibration); it is kept only so the line
  format (2 fields = force) stays the same.

  Commands in (from arduino_bridge):
      G1   close the gripper (it now holds the rod)      /gripper_cmd 1
      G0   open the gripper (it is now empty)            /gripper_cmd 0
  G moves the gripper servo and switches the mass used for the correction.

  The BNO055 +y axis must be aligned with the strain gauge axis.
*/
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <HX711.h>
#include <Servo.h>

#define BNO_ADDR   0x28
#define HX711_DOUT 2
#define HX711_SCK  3
#define GRIPPER_PIN 9   // servo signal
#define TRIG_PIN   7    // HC-SR04
#define ECHO_PIN   5

// Hobby servo; angles found with gripper_test.ino.
const int GRIPPER_OPEN_DEG  = 90;   // Y3: 50 -> 90, clears the neighbouring rods (user)
const int GRIPPER_CLOSE_DEG = 115;
const unsigned long ACC_PERIOD_MS = 10;  // accelerometer line every 10 ms (100 Hz)
const unsigned long DIST_PERIOD_MS = 50; // distance line every 50 ms (20 Hz)
// pulseIn blocks the loop up to this long; 3000 us = ~0.5 m range (sound at 343 m/s)
const unsigned long ECHO_TIMEOUT_US = 3000;

// Raw counts per newton (bench calibration, push, 0-2 kg: 205.29 counts/g / g,
// see docs/C1_force_units). Negative so pushing reads positive in this mounting.
const float F_CAL_FACTOR = -20934.0f;
// Raw counts with nothing on the gauge (gauge axis horizontal, a_y = 0),
// docs/C6_remove_tare. 0 = not measured yet: raw then reads counts / F_CAL_FACTOR.
const long  F_OFFSET     = -306973;   // C6, 2026-12-05 (raw +14.664 N with offset 0)
// Masses: only used for the unused corrected field; the bridge has its own.
const float GRIPPER_MASS = 0.336f;    // kg below the gauge, C3 2026-12-05 (raw 3.29 N / g)
const float ROD_MASS     = 0.060f;    // kg, kitchen scale (2 rods, 60 g each), C3 2026-12-05

float m = GRIPPER_MASS;  // kg currently below the gauge

HX711 strain_gauge;
Servo gripper;
Adafruit_BNO055 bno(55, BNO_ADDR, &Wire);

// Acceleration the load feels along the gauge axis (the BNO055's +y axis),
// m/s^2. The BNO055 fusion splits it into gravity (from orientation) + motion.
float getAxialAcceleration() {
  float gravity = bno.getVector(Adafruit_BNO055::VECTOR_GRAVITY).y();
  float motion  = bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL).y();
  return gravity + motion;
}

void setGripper(bool close) {
  gripper.write(close ? GRIPPER_CLOSE_DEG : GRIPPER_OPEN_DEG);
  m = GRIPPER_MASS + (close ? ROD_MASS : 0.0f);
}

// Handles "G<0|1>" lines from the bridge; other characters are skipped.
void readCommands() {
  while (Serial.available()) {
    if (Serial.read() == 'G') setGripper(Serial.parseInt() != 0);
  }
}

// An Arduino reset (e.g. the bridge opening the port) can land in the middle of
// a BNO055 read; the BNO055 is not reset and keeps holding SDA low, so every
// later boot hangs. Clocking SCL until SDA is released frees it (I2C bus clear).
void clearI2CBus() {
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  for (int i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    pinMode(SCL, OUTPUT);       // drive SCL low ...
    digitalWrite(SCL, LOW);
    delayMicroseconds(5);
    pinMode(SCL, INPUT_PULLUP); // ... and release it high
    delayMicroseconds(5);
  }
}

void setup() {
  Serial.begin(115200);
  clearI2CBus();
  Wire.begin();
  Wire.setWireTimeout(3000, true);  // a stuck transfer times out instead of hanging the loop
  Serial.setTimeout(10);  // parseInt never stalls the loop for long
  gripper.attach(GRIPPER_PIN);
  gripper.write(GRIPPER_OPEN_DEG);

  if (!bno.begin(OPERATION_MODE_IMUPLUS)) {  // accel + gyro fusion
    Serial.println("BNO055 not found");
    while (true) {}
  }

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  strain_gauge.begin(HX711_DOUT, HX711_SCK);
  strain_gauge.set_scale(F_CAL_FACTOR);
  strain_gauge.set_offset(F_OFFSET);
}

// Accelerometer (gravity + motion, as measured), one line every ACC_PERIOD_MS.
void sendAccel() {
  static unsigned long last = 0;
  if (millis() - last < ACC_PERIOD_MS) return;
  last = millis();
  imu::Vector<3> a = bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
  Serial.print(a.x(), 2);
  Serial.print(',');
  Serial.print(a.y(), 2);
  Serial.print(',');
  Serial.println(a.z(), 2);
}

// HC-SR04 echo time (us), one line every DIST_PERIOD_MS; the bridge turns it
// into a distance with the C5 calibration. No line when nothing echoes in range.
void sendDistance() {
  static unsigned long last = 0;
  if (millis() - last < DIST_PERIOD_MS) return;
  last = millis();
  digitalWrite(TRIG_PIN, HIGH);  // 10 us pulse starts a measurement
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (us) Serial.println(us);
}

void loop() {
  readCommands();
  sendAccel();
  sendDistance();
  if (!strain_gauge.is_ready()) return;  // runs at the HX711 rate (10 or 80 Hz)

  float load = m * getAxialAcceleration();  // the load's own weight + inertia
  float raw = strain_gauge.get_units(1);
  float force = raw - load;
  Serial.print(force, 2);
  Serial.print(',');
  Serial.println(raw, 2);
}
