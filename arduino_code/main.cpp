
// #include <Arduino.h>
// #include <HX711.h>

// const int DOUT_PIN = 2;
// const int SCK_PIN = 3;

// HX711 loadcell;

// void setup() {
//     Serial.begin(115200);
//     loadcell.begin(DOUT_PIN, SCK_PIN);
// }

// void loop() {
//     if (loadcell.is_ready()) {
//         long raw = loadcell.read();

//         Serial.print(millis());
//         Serial.print(",");
//         Serial.println(raw);
//     }

//     delay(100);
// }


#include <Arduino.h>
#include <HX711.h>
#include <math.h>

// Existing HX711 wiring
constexpr uint8_t HX_DOUT_PIN = 2; //A0;
constexpr uint8_t HX_SCK_PIN  = 3; //A1;

// New HC-SR04 wiring
constexpr uint8_t TRIG_PIN = 9;
constexpr uint8_t ECHO_PIN = 10;

constexpr unsigned long SAMPLE_INTERVAL_MS = 100;
constexpr unsigned long ECHO_TIMEOUT_US = 30000;

HX711 scale;
unsigned long lastSampleMs = 0;

// Read distance from ultrasonic sensor
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(12);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long durationUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

  if (durationUs == 0) {
    return NAN;  // No valid echo
  }

  return durationUs * 0.0343f / 2.0f;
}

void setup() {
  Serial.begin(115200);

  // Initialize loadcell
  scale.begin(HX_DOUT_PIN, HX_SCK_PIN);

  // Initialize ultrasound sensor
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
}

void loop() {
  unsigned long nowMs = millis();

  // Sampling interval: 100 ms
  if (nowMs - lastSampleMs < SAMPLE_INTERVAL_MS) {
    return;
  }

  lastSampleMs = nowMs;

  // Read loadcell
  bool loadcellReady = scale.wait_ready_timeout(30);
  long raw = loadcellReady ? scale.read() : 0;

  // Read ultrasound sensor
  float distanceCm = readDistanceCm();

  // Send CSV: time, loadcell, distance
  Serial.print(nowMs);
  Serial.print(',');

  if (loadcellReady) {
    Serial.print(raw);
  } else {
    Serial.print("nan");
  }

  Serial.print(',');

  if (isnan(distanceCm)) {
    Serial.println("nan");
  } else {
    Serial.println(distanceCm, 2);
  }
}
