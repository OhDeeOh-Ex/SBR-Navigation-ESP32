#include <Arduino.h>
#include <Wire.h>
#include "LineFollowing.h"
#include "driver/twai.h"
#include <math.h>

// ESP32-C3  -> ADS7830 I2C wiring
constexpr uint8_t SDA_PIN = 5;
constexpr uint8_t SCL_PIN = 6;
constexpr uint8_t ADC_ADDR = 0x48;
constexpr int SENSOR_COUNT = 6;

// Preliminary calibration fixed-height white/black test.
// S1..S6 correspond to ADS7830 channels 0..5, in physical left-to-right order.
const float WHITE[SENSOR_COUNT] = {54, 17, 23, 16, 20, 19};
const float BLACK[SENSOR_COUNT] = {221, 181, 194, 176, 189, 204};

constexpr float Kp = 0.15f;                // Same value as 11 passing tests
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
        TWAI_ALERT_BUS_OFF |
        TWAI_ALERT_BUS_ERROR |
        TWAI_ALERT_RX_QUEUE_FULL;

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

// Read CAN messages, only printing periodically
void pollCAN() {
    if (!canReady) return;

    twai_message_t message;
    static uint32_t lastLog = 0;

    while (twai_receive(&message, 0) == ESP_OK) {
        if (millis() - lastLog < 500) continue;
        lastLog = millis();

        Serial.print("CAN RX | ID: 0x");
        Serial.print(message.identifier, HEX);
        Serial.print(" | DLC: ");
        Serial.println(message.data_length_code);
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
// Check CAN transmission and bus errors
void pollCANAlerts() {
    if (!canReady) return;

    uint32_t alerts = 0;
    if (twai_read_alerts(&alerts, 0) != ESP_OK) return;

    if (alerts & TWAI_ALERT_TX_SUCCESS) {
        Serial.println("CAN TX SUCCESS");
    }

    if (alerts & TWAI_ALERT_TX_FAILED) {
        Serial.println("CAN TX FAILED");
    }

    if (alerts & TWAI_ALERT_BUS_OFF) {
        Serial.println("CAN BUS OFF - stop testing");
    }

    if (alerts & TWAI_ALERT_BUS_ERROR) {
        Serial.println("CAN BUS ERROR");
    }

    if (alerts & TWAI_ALERT_RX_QUEUE_FULL) {
        Serial.println("CAN RX QUEUE FULL");
    }
}
// TEMPORARY: Check CAN status even when no messages arrive
void printCANStatus() {
    if (!canReady) return;

    static uint32_t lastLog = 0;
    if (millis() - lastLog < 1000) return;
    lastLog = millis();

    twai_status_info_t status;

    if (twai_get_status_info(&status) != ESP_OK) {
        Serial.println("CAN status read failed");
        return;
    }

    Serial.print("CAN STATUS | State: ");
    Serial.print((int)status.state);
    Serial.print(" | RX queued: ");
    Serial.print(status.msgs_to_rx);
    Serial.print(" | RX errors: ");
    Serial.print(status.rx_error_counter);
    Serial.print(" | Bus errors: ");
    Serial.println(status.bus_error_count);
}
// Send steering values to S3 over CAN, without activating motors

constexpr uint32_t NAV_CAN_ID = 0x20F;
constexpr bool TEST_NAV_REQUESTS = true;
void sendNavigationPreview(const LineResult &result) {
    if (!canReady) return;
    static uint32_t lastTx = 0;
    static uint8_t sequence = 0;

    if (millis() - lastTx < 100) return;
    lastTx = millis();

    float turn = result.lineDetected
        ? constrain(result.steering, -1.0f, 1.0f)
        : 0.0f;

    // Convert steering fraction to CAN value
    int16_t turnRaw = (int16_t)(turn * 32767.0f);
    uint16_t encodedTurn = (uint16_t)turnRaw;

    twai_message_t message = {};

    message.identifier = NAV_CAN_ID;
    message.extd = 0;  // Standard 11-bit CAN ID
    message.rtr = 0;
    message.ss = 1;
    message.data_length_code = 6;

    // Initial forward tracking trial
    const float testSpeed = 0.15f;
    const bool request = TEST_NAV_REQUESTS && result.lineDetected;

    const int16_t speedRaw =
        request ? (int16_t)(testSpeed * 32767.0f) : 0;

    const uint16_t speedEncoded = (uint16_t)speedRaw;

    message.data[0] = (speedEncoded >> 8) & 0xFF;
    message.data[1] = speedEncoded & 0xFF;

    // Steering fraction, big-endian
    message.data[2] = (encodedTurn >> 8) & 0xFF;
    message.data[3] = encodedTurn & 0xFF;

    // Request navigation only when a line is detected
    message.data[4] = 0x02 |
        ((TEST_NAV_REQUESTS && result.lineDetected) ? 0x01 : 0x00);

    message.data[5] = sequence++;

    esp_err_t status = twai_transmit(
        &message, pdMS_TO_TICKS(5)
    );

    // TEMPORARY: Check if navigation messages are being transmitted
    if (status == ESP_OK) {
        static uint32_t lastLog = 0;

        if (millis() - lastLog >= 1000) {
            lastLog = millis();

            Serial.print("NAV TX QUEUED | ID: 0x");
            Serial.print(message.identifier, HEX);
            Serial.print(" | Turn: ");
            Serial.println(turn, 2);
        }
    } else {
        Serial.println("NAV PREVIEW TX FAILED");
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
            pollCAN();
            pollCANAlerts();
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
    // Check CAN regularly between sensor readings
    for (int i = 0; i < 20; i++) {
        pollCAN();
        pollCANAlerts();
        delay(5);
    }
    sendNavigationPreview(result);
}
