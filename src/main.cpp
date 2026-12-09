
#include <Arduino.h>
#include <Wire.h>

#define SDA_PIN 5
#define SCL_PIN 6

void setup() {
    Serial.begin(115200);
    delay(2000);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);

    Serial.println("ESP32-C3 I2C Scanner");
}

void loop() {
    int devices = 0;

    Serial.println("Scanning I2C bus...");

    for (uint8_t address = 1; address < 127; address++) {
        Wire.beginTransmission(address);

        if (Wire.endTransmission() == 0) {
            Serial.print("Device found at 0x");
            if (address < 16) Serial.print("0");
            Serial.println(address, HEX);
            devices++;
        }
    }

    if (devices == 0) {
        Serial.println("No I2C devices found!");
    }

    delay(3000);
}
