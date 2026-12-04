/*
  Gripper angle test: find GRIPPER_OPEN_DEG / GRIPPER_CLOSE_DEG for
  force_sensor.ino.

  Open the Serial Monitor at 115200 baud and type an angle (0-180), Enter.
  The servo goes there and the sketch prints the angle it was sent.
  Step in small increments near the closed position so the servo
  doesn't stall against the rod (it heats up and can strip its gears).
*/
#include <Servo.h>

#define GRIPPER_PIN 9      // same as force_sensor.ino
const int START_DEG = 50;  // = GRIPPER_OPEN_DEG in force_sensor.ino

Servo gripper;

void setup() {
  Serial.begin(115200);
  gripper.attach(GRIPPER_PIN);
  gripper.write(START_DEG);
  Serial.print("Gripper at ");
  Serial.print(START_DEG);
  Serial.println(" deg. Type an angle 0-180:");
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  int angle = constrain(line.toInt(), 0, 180);
  gripper.write(angle);
  Serial.print("-> ");
  Serial.print(angle);
  Serial.println(" deg");
}
