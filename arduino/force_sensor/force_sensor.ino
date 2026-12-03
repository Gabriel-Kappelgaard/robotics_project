/*
  Uno R3: HX711 strain gauge + BNO055.
  Streams the force magnitude on the gauge, with the load's own weight and
  inertia removed (corrected), and as measured (raw), in millinewtons
  (115200 baud):
      corrected_mN,raw_mN

  Fusion: the BNO055 (IMUPLUS mode) gives gravity along the gauge axis from
  its orientation estimate, plus the arm's motion acceleration. The mass
  hanging below the gauge times their sum is the force the load itself puts
  on the gauge, so it is subtracted. The gripper is on the gauge at tare, so
  for it only the change from the tare pose is subtracted.

  Commands in (from arduino_bridge, /gripper_cmd):
      G1   close the gripper (it now holds the rod)
      G0   open the gripper (it is now empty)
  Both move the gripper servo and switch the mass used for the correction.

  The BNO055 z axis must be aligned with the strain gauge axis.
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

// TODO assumed: the gripper is a hobby servo. Set the angles on the gripper.
const int GRIPPER_OPEN_DEG  = 90;
const int GRIPPER_CLOSE_DEG = 10;

const float F_CAL_FACTOR = 20934.0f;  // raw counts per newton
const float GRIPPER_MASS = 0.5f;      // kg below the gauge at tare. TODO measure, assumed for now
const float ROD_MASS     = 0.0f;      // kg. TODO measure

float m = GRIPPER_MASS;  // kg currently below the gauge

HX711 strain_gauge;
Servo gripper;
Adafruit_BNO055 bno(55, BNO_ADDR, &Wire);
float acc_tare;  // axial acceleration at tare, m/s^2

// Acceleration the load feels along the gauge axis, m/s^2.
// The BNO055 fusion splits it into gravity (from orientation) + motion.
// If moving the arm without contact makes the reading worse, return
// -(gravity + motion) instead.
float getAxialAcceleration() {
  float gravity = bno.getVector(Adafruit_BNO055::VECTOR_GRAVITY).z();
  float motion  = bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL).z();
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

  delay(500);  // let both sensors settle, keep the arm still and the gripper empty
  strain_gauge.tare(20);
  acc_tare = 0;
  for (int i = 0; i < 20; i++) {
    acc_tare += getAxialAcceleration() / 20;
    delay(10);
  }
}

void loop() {
  readCommands();
  if (!strain_gauge.is_ready()) return;  // runs at the HX711 rate (10 or 80 Hz)

  // The tare removed GRIPPER_MASS * acc_tare; the rod was not there at tare.
  float load = m * getAxialAcceleration() - GRIPPER_MASS * acc_tare;
  float raw = strain_gauge.get_units(1);
  float force = raw - load;
  Serial.print(lround(fabs(force) * 1000));
  Serial.print(',');
  Serial.println(lround(fabs(raw) * 1000));
}
