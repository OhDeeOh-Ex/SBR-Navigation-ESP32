
#include <Arduino.h>
#include <Wire.h>

#define SDA_PIN 5
#define SCL_PIN 6
#define ADC_ADDR 0x48

// Read one ADS7830 analogue input (0-7)
int readADC(uint8_t channel) {
    const uint8_t mux[8] = {0, 4, 1, 5, 2, 6, 3, 7};

    if (channel > 7) return -1;

    // Single-ended, external reference, ADC enabled
    uint8_t command = 0x84 | (mux[channel] << 4);

    Wire.beginTransmission(ADC_ADDR);
    Wire.write(command);

    if (Wire.endTransmission(false) != 0) {
        return -1;
    }

    if (Wire.requestFrom((uint8_t)ADC_ADDR,
                         (uint8_t)1) != 1) {
        return -1;
    }

    return Wire.read();
}

void setup() {
    Serial.begin(115200);
    delay(2000);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);

    Serial.println("IR Sensor Array Test");
}

void loop() {
    for (int i = 0; i < 6; i++) {
        int value = readADC(i);

        Serial.print("S");
        Serial.print(i + 1);
        Serial.print(": ");
        Serial.print(value);

        if (i < 5) Serial.print(" | ");
    }

    Serial.println();
    delay(200);
}

