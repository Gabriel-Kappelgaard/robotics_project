/*
  Uno R3: HX711 strain gauge + BNO055.
  Streams the force on the gauge, with the load's own weight and inertia
  removed (corrected), and as measured (raw), in newtons, 2 decimals (115200 baud):
      corrected_N,raw_N
  Signed: pushing along the gauge is positive, pulling (e.g. the weight of
  a hanging load) is negative; a sideways hit on the rod bends the gauge
  and can read either way. waypoints compares the size to its thresholds.

  Fusion: the BNO055 (IMUPLUS mode) gives gravity along the gauge axis from
  its orientation estimate, plus the arm's motion acceleration. The load
  hanging below the gauge is zeroed at tare, so the mass times the change in
  that acceleration since the tare is the force the load itself adds, and it
  is subtracted.

  Commands in (from arduino_bridge):
      G1   close the gripper (it now holds the rod)      /gripper_cmd 1
      G0   open the gripper (it is now empty)            /gripper_cmd 0
      T    tare: zero the gauge and the acceleration     /force_tare
  G moves the gripper servo and switches the mass used for the correction.
  Tare whenever the load hanging on the gauge changes (rod lifted, rod
  released), with the arm still and nothing touching the tool. Streaming
  pauses for about a second while it tares.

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
const float GRIPPER_MASS = 0.5f;      // kg below the gauge at tare. TODO measure, assumed for now
const float ROD_MASS     = 0.1f;      // kg

float m = GRIPPER_MASS;  // kg currently below the gauge

HX711 strain_gauge;
Servo gripper;
Adafruit_BNO055 bno(55, BNO_ADDR, &Wire);
float acc_tare;  // axial acceleration at tare, m/s^2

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

// Zero the gauge and the acceleration at the current pose and load.
// Keep the arm still and nothing touching the tool.
void tare(int samples) {
  strain_gauge.tare(samples);
  acc_tare = 0;
  for (int i = 0; i < 20; i++) {
    acc_tare += getAxialAcceleration() / 20;
    delay(10);
  }
}

// Handles "G<0|1>" and "T" lines from the bridge; other characters are skipped.
void readCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'G') setGripper(Serial.parseInt() != 0);
    else if (c == 'T') tare(10);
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
  tare(20);
}

void loop() {
  readCommands();
  if (!strain_gauge.is_ready()) return;  // runs at the HX711 rate (10 or 80 Hz)

  // The tare zeroed the load's force at acc_tare; remove only the change.
  float load = m * (getAxialAcceleration() - acc_tare);
  float raw = strain_gauge.get_units(1);
  float force = raw - load;
  Serial.print(force, 2);
  Serial.print(',');
  Serial.println(raw, 2);
}
