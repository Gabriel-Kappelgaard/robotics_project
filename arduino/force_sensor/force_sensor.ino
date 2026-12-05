/*
  Uno R3: HX711 strain gauge + BNO055.
  Streams the force on the gauge, with the load's own weight and inertia
  removed (corrected), and as measured (raw), in newtons, 2 decimals (115200 baud):
      corrected_N,raw_N
  Signed: pushing along the gauge is positive, pulling (e.g. the weight of
  a hanging load) is negative; a sideways hit on the rod bends the gauge
  and can read either way. waypoints compares the size to its thresholds.

  Zero: fixed, calibrated (F_OFFSET, docs/C6_remove_tare); no tare.
  Fusion: the BNO055 (IMUPLUS mode) gives gravity along the gauge axis from
  its orientation estimate, plus the arm's motion acceleration (a_y). The
  load below the gauge (gripper, + rod when closed) adds m * a_y, which is
  subtracted:  corrected = raw - m * a_y   (masses: docs/C3_gripper_mass).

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
#define GRIPPER_PIN 9   // servo signal. TODO check wiring

// Hobby servo; angles found with gripper_test.ino.
const int GRIPPER_OPEN_DEG  = 50;
const int GRIPPER_CLOSE_DEG = 115;

// Raw counts per newton (bench calibration, push, 0-2 kg: 205.29 counts/g / g,
// see docs/C1_force_units). Negative so pushing reads positive in this mounting.
const float F_CAL_FACTOR = -20934.0f;
// Raw counts with nothing on the gauge (gauge axis horizontal, a_y = 0),
// docs/C6_remove_tare. 0 = not measured yet: raw then reads counts / F_CAL_FACTOR.
const long  F_OFFSET     = -306973;   // C6, 2026-12-05 (raw +14.664 N with offset 0)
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

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);  // parseInt never stalls the loop for long
  gripper.attach(GRIPPER_PIN);
  gripper.write(GRIPPER_OPEN_DEG);

  if (!bno.begin(OPERATION_MODE_IMUPLUS)) {  // accel + gyro fusion
    Serial.println("BNO055 not found");
    while (true) {}
  }

  strain_gauge.begin(HX711_DOUT, HX711_SCK);
  strain_gauge.set_scale(F_CAL_FACTOR);
  strain_gauge.set_offset(F_OFFSET);
}

void loop() {
  readCommands();
  if (!strain_gauge.is_ready()) return;  // runs at the HX711 rate (10 or 80 Hz)

  float load = m * getAxialAcceleration();  // the load's own weight + inertia
  float raw = strain_gauge.get_units(1);
  float force = raw - load;
  Serial.print(force, 2);
  Serial.print(',');
  Serial.println(raw, 2);
}
