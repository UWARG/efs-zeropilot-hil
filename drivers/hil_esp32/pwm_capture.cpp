/*
packet format (matches hil_config.py's PWM_CAPTURE_FORMAT = ">B5H"):

[0xAA][0x02 type byte][5 x uint16, big endian][XOR checksum][0x55] (14 bytes total)
*/

#include "pwm_capture.h"

// 15->elevator (STM32 PE4 TIM3CH2), 4->aileron (PE3 TIM3CH1), 5->rudder (PE6 TIM3CH4),
// 6->flap (PE9 TIM1CH1), 7->throttle (PE5 TIM3CH3)
static const uint8_t PWM_CAPTURE_PINS[PWM_CAPTURE_NUM_CHANNELS] = {15, 4, 5, 6, 7};

// order matches hil_config.py's PWM_CHANNEL_NAMES:
// elevator, aileron, rudder, flap, throttle

// per channel pulse width, rising edge time, and last pin level, updated by pollPwmCapture()
static uint16_t g_pulseWidthUs[PWM_CAPTURE_NUM_CHANNELS] = {0};
static uint32_t g_risingEdgeUs[PWM_CAPTURE_NUM_CHANNELS] = {0};
static bool g_lastLevel[PWM_CAPTURE_NUM_CHANNELS] = {false};

// standard RC servo pulse is 1000-2000 us (1500 us center) at 50 Hz, with margin of 200 us
static constexpr uint32_t PWM_MIN_VALID_US = 800;
static constexpr uint32_t PWM_MAX_VALID_US = 2200;

void setupPwmCapture() {
    for (int i = 0; i < PWM_CAPTURE_NUM_CHANNELS; i++) {
        pinMode(PWM_CAPTURE_PINS[i], INPUT_PULLDOWN);
    }
}

// called every loop, checks each pin for a change since the last check
void pollPwmCapture() {
    const uint32_t now = micros();

    for (int i = 0; i < PWM_CAPTURE_NUM_CHANNELS; i++) {
        bool level = digitalRead(PWM_CAPTURE_PINS[i]);

        if (level != g_lastLevel[i]) {
            g_lastLevel[i] = level;
            
            if (level == HIGH) {
                // rising edge: pulse starting
                g_risingEdgeUs[i] = now;
            } else {
                // falling edge: pulse finished
                uint32_t width = now - g_risingEdgeUs[i];
                // reject anything outside a range
                if (width >= PWM_MIN_VALID_US && width <= PWM_MAX_VALID_US) {
                    g_pulseWidthUs[i] = (uint16_t)width;
                }
            }
        }
    }
}

static uint8_t crc8(const uint8_t* data, size_t len) { // just an XOR checksum
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
    }
    return crc;
}

void sendPwmCapturePacket() {
    // payload = type byte + 5 x uint16 big endian, matching
    // hil_config.py's PWM_CAPTURE_FORMAT = ">B5H"
    uint8_t payload[1 + PWM_CAPTURE_NUM_CHANNELS * 2];
    payload[0] = PWM_CAPTURE_PACKET_TYPE;

    for (int i = 0; i < PWM_CAPTURE_NUM_CHANNELS; i++) {
        uint16_t width = g_pulseWidthUs[i];
        payload[1 + i * 2] = (width >> 8) & 0xFF; // big endian high byte
        payload[1 + i * 2 + 1] = width & 0xFF; // big endian low byte
    }

    uint8_t crc = crc8(payload, sizeof(payload));

    Serial.write(0xAA);
    Serial.write(payload, sizeof(payload));
    Serial.write(crc);
    Serial.write(0x55);
}
