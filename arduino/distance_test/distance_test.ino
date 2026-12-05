/*
  HC-SR04 distance test: check the wiring before reassembly.

  Wiring: VCC 5V, GND GND, Trig D7, Echo D5.
  Open the Serial Monitor at 115200 baud. Prints the distance in mm
  10 times a second, or "no echo" if nothing comes back within 25 ms
  (about 4 m). Move a hand in front of the sensor: the value should follow.
*/
#define TRIG_PIN 7
#define ECHO_PIN 5
const unsigned long TIMEOUT_US = 25000;

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
}

void loop() {
  digitalWrite(TRIG_PIN, HIGH);  // 10 us pulse starts a measurement
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long us = pulseIn(ECHO_PIN, HIGH, TIMEOUT_US);  // echo time, there and back
  if (us == 0) {
    Serial.println("no echo");
  } else {
    Serial.print(us * 0.343f / 2.0f, 1);  // speed of sound 343 m/s = 0.343 mm/us
    Serial.println(" mm");
  }
  delay(100);
}
