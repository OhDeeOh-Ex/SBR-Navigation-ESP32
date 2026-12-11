#include <Arduino.h>
#include <Wire.h>
#include "LineFollowing.h"
#include "driver/twai.h"

// ESP32-C3  -> ADS7830 I2C wiring
constexpr uint8_t SDA_PIN = 5;
constexpr uint8_t SCL_PIN = 6;
constexpr uint8_t ADC_ADDR = 0x48;
constexpr int SENSOR_COUNT = 6;

// Preliminary calibration fixed-height white/black test.
// S1..S6 correspond to ADS7830 channels 0..5, in physical left-to-right order.
const float WHITE[SENSOR_COUNT] = {54, 17, 23, 16, 20, 19};
const float BLACK[SENSOR_COUNT] = {221, 181, 194, 176, 189, 204};

constexpr float Kp = 0.2f;                // Same value as 11 passing tests
constexpr float NOISE_FLOOR = 0.45f;      // Ignore weak background readings
constexpr float DETECT_THRESHOLD = 0.50f; // At least one sensor must see the line clearly

// Read one ADS7830 analogue input (0..7), preserving tested I2C command.
int readADC(uint8_t channel) {
    const uint8_t mux[8] = {0, 4, 1, 5, 2, 6, 3, 7};
    if (channel > 7) return -1;

    const uint8_t command = 0x84 | (mux[channel] << 4);
    Wire.beginTransmission(ADC_ADDR);
    Wire.write(command);
    if (Wire.endTransmission(false) != 0) return -1;
    if (Wire.requestFrom((uint8_t)ADC_ADDR, (uint8_t)1) != 1) return -1;
    return Wire.read();
}

float calibratedStrength(int raw, int sensorIndex) {
    const float span = BLACK[sensorIndex] - WHITE[sensorIndex];
    if (span <= 0.0f) return 0.0f;

    float strength = (raw - WHITE[sensorIndex]) / span;
    if (strength < 0.0f) strength = 0.0f;
    if (strength > 1.0f) strength = 1.0f;
    if (strength < NOISE_FLOOR) strength = 0.0f;
    return strength;
}

constexpr int CAN_TX_PIN = 4;
constexpr int CAN_RX_PIN = 7;

bool canReady = false;

void setupCAN() {
    twai_general_config_t general =
        TWAI_GENERAL_CONFIG_DEFAULT(
            (gpio_num_t)CAN_TX_PIN,
            (gpio_num_t)CAN_RX_PIN,
            TWAI_MODE_NORMAL
        );

    general.rx_queue_len = 64;
    general.alerts_enabled =
    TWAI_ALERT_TX_SUCCESS |
    TWAI_ALERT_TX_FAILED |
    TWAI_ALERT_BUS_OFF;

    twai_timing_config_t timing =
        TWAI_TIMING_CONFIG_1MBITS();

    twai_filter_config_t filter =
        TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&general, &timing, &filter) != ESP_OK) {
        Serial.println("CAN driver installation FAILED");
        return;
    }

    if (twai_start() != ESP_OK) {
        Serial.println("CAN driver start FAILED");
        return;
    }

    canReady = true;
    Serial.println("CAN ready at 1 Mbps - NORMAL mode");
}

void pollCAN() {
    if (!canReady) return;

    twai_message_t message;
    int printed = 0;

    // Drain the receive queue, but limit serial output.
    while (twai_receive(&message, 0) == ESP_OK) {
        if (printed++ >= 4) continue;

        Serial.print("CAN RX | ID: 0x");
        Serial.print(message.identifier, HEX);
        Serial.print(" | DLC: ");
        Serial.print(message.data_length_code);
        Serial.print(" | Data:");

        if (!message.rtr) {
            for (int i = 0; i < message.data_length_code && i < 8; i++) {
                Serial.print(" ");
                if (message.data[i] < 16) Serial.print("0");
                Serial.print(message.data[i], HEX);
            }
        }

        Serial.println();
    }
}
constexpr uint32_t NAV_TEST_CAN_ID = 0x18FF50C3;
constexpr bool ENABLE_CAN_TEST_TX = true;

void sendCANTest() {
    if (!canReady || !ENABLE_CAN_TEST_TX) return;

    static uint8_t attempts = 0;
    static unsigned long lastAttempt = 0;

    if (attempts >= 5) return;
    if (millis() < 3000) return;
    if (millis() - lastAttempt < 1000) return;

    lastAttempt = millis();
    attempts++;

    twai_message_t message = {};

    message.identifier = NAV_TEST_CAN_ID;
    message.extd = 1;  // 29-bit extended CAN ID
    message.rtr = 0;
    message.ss = 1;    // Single-shot: no automatic retries
    message.data_length_code = 8;

    // Test-only signature: "NAVTEST" + sequence number
    const uint8_t payload[7] = {
        'N', 'A', 'V', 'T', 'E', 'S', 'T'
    };

    for (int i = 0; i < 7; i++) {
        message.data[i] = payload[i];
    }

    message.data[7] = attempts;

    esp_err_t result = twai_transmit(
        &message,
        pdMS_TO_TICKS(10)
    );

    if (result == ESP_OK) {
        Serial.print("CAN TX QUEUED | ID: 0x");
        Serial.print(message.identifier, HEX);
        Serial.print(" | Test: ");
        Serial.println(attempts);
    } else {
        Serial.print("CAN TX QUEUE FAILED | Error: ");
        Serial.println((int)result);
    }
}

void pollCANAlerts() {
    if (!canReady) return;

    uint32_t alerts = 0;

    if (twai_read_alerts(&alerts, 0) != ESP_OK) {
        return;
    }

    if (alerts & TWAI_ALERT_TX_SUCCESS) {
        Serial.println("CAN TX SUCCESS");
    }

    if (alerts & TWAI_ALERT_TX_FAILED) {
        Serial.println("CAN TX FAILED");
    }

    if (alerts & TWAI_ALERT_BUS_OFF) {
        Serial.println("CAN BUS OFF - stop testing");
    }
}
void setup() {
    Serial.begin(115200);
    delay(2000);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);
    Serial.println("Initialising CAN...");
    setupCAN();

    Serial.println("CAN: C3 -> S3 TEST");
    Serial.println("Move the 19 mm black line left/centre/right under the array.");
    Serial.println("CAN test frames only - no motor commands sent.");
}

void loop() {
    int raw[SENSOR_COUNT];
    float strengths[SENSOR_COUNT];
    float strongest = 0.0f;

    for (int i = 0; i < SENSOR_COUNT; ++i) {
        raw[i] = readADC(i);
        if (raw[i] < 0) {
            Serial.println("ADC read failed: line lost, steering disabled");
            delay(100);
            return;
        }

        strengths[i] = calibratedStrength(raw[i], i);
        if (strengths[i] > strongest) strongest = strengths[i];
    }

    // Keep your existing, previously tested weighted-position/P algorithm.
    LineResult result = calculateLineFollowing(strengths, Kp);

    // Additional real-world guard: weak ambient/background readings aren't a line.
    if (strongest < DETECT_THRESHOLD || !result.lineDetected) {
        result = {0.0f, 0.0f, false};
    }

    Serial.print("RAW: ");
    for (int i = 0; i < SENSOR_COUNT; ++i) {
        if (i > 0) Serial.print(",");
        Serial.print(raw[i]);
    }

    Serial.print(" | CAL: ");
    for (int i = 0; i < SENSOR_COUNT; ++i) {
        if (i > 0) Serial.print(",");
        Serial.print(strengths[i], 2);
    }

    if (result.lineDetected) {
        Serial.print(" | LINE | Error: ");
        Serial.print(result.error, 2);
        Serial.print(" | Steering: ");
        Serial.println(result.steering, 2);
    } else {
        Serial.println(" | LINE LOST | Error: 0.00 | Steering: 0.00");
    }
    pollCAN();
    sendCANTest();
    pollCANAlerts();
    delay(100);  // 10 Hz for hand testing; increase for robot control later.
}
