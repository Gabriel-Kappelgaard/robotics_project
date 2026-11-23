
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>

Adafruit_BNO055 bno(55, 0x28, &Wire);

void setup() {
    Serial.begin(115200);

    Wire.begin();
    Wire.setClock(50000);

    delay(1000);

    if (!bno.begin()) {
        Serial.println("BNO055 initialization failed!");
        while (true) {
            delay(100);
        }
    }

    delay(1000);

    Serial.println("BNO055 initialized");
}

void loop() {

    // Acceleration including gravity
    imu::Vector<3> acc =
        bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);

    // Orientation
    imu::Vector<3> euler =
        bno.getVector(Adafruit_BNO055::VECTOR_EULER);

    // Sensor status
    uint8_t status = 0;
    uint8_t selfTest = 0;
    uint8_t error = 0;

    //bno.getSystemStatus(&status, &selfTest, &error);

    Serial.print("Mode: ");
    Serial.print((int)bno.getMode());

    Serial.print(" | Acc X: ");
    Serial.print(acc.x(), 2);

    Serial.print(" Y: ");
    Serial.print(acc.y(), 2);

    Serial.print(" Z: ");
    Serial.print(acc.z(), 2);

    Serial.print(" | Heading: ");
    Serial.print(euler.x(), 2);

    Serial.print(" Roll: ");
    Serial.print(euler.y(), 2);

    Serial.print(" Pitch: ");
    Serial.print(euler.z(), 2);

    Serial.print(" | Status: ");
    Serial.print(status);

    Serial.print(" | SelfTest: ");
    Serial.print(selfTest);

    Serial.print(" | Error: ");
    Serial.println(error);

    delay(500);
}
