// pins.h - ESP32-S3 SuperMini pin map for the ECU simulator.
//
// Kept off the S3's strapping pins (0, 3, 45, 46), USB (19, 20), the
// flash/PSRAM bus (26-37 on the FH4R2) and the UART0 console (43, 44).
// I2C and the encoders match the cluster trainer, so the LCD harness and
// encoder wiring carry over.
#pragma once
#include <stdint.h>

constexpr uint8_t PIN_SDA = 8;           // 20x4 LCD (PCF8574 backpack)
constexpr uint8_t PIN_SCL = 9;

// Encoders: A, B to GPIO, C (middle) to ground; push switch to GPIO + ground.
// 10k external pull-ups + 10 nF to ground on A and B (see README).
constexpr uint8_t PIN_PROF_A = 6,  PIN_PROF_B = 7,  PIN_PROF_BTN = 10;  // profile select
constexpr uint8_t PIN_ECT_A = 1,   PIN_ECT_B = 2;                       // coolant temp
constexpr uint8_t PIN_APP_A = 11,  PIN_APP_B = 12;                      // accelerator pedal
constexpr uint8_t PIN_VSS_A = 13,  PIN_VSS_B = 14;                      // vehicle speed

constexpr uint8_t PIN_KEY = 15;     // key-on toggle to ground (closed = key on)
constexpr uint8_t PIN_START = 16;   // momentary start button to ground

constexpr uint8_t PIN_CAN_TX = 4;   // SN65HVD230 D
constexpr uint8_t PIN_CAN_RX = 5;   // SN65HVD230 R

// DLC pin 16 high-side switch: GPIO -> N-FET gate (10k pull-down on the gate)
// -> pulls the P-FET gate low (10k pull-up to 12 V). HIGH = pin 16 powered.
// Both pulls hold it OFF while the S3 boots.
constexpr uint8_t PIN_DLC16 = 17;

// Yellow CEL on the box: GPIO -> 1k -> NPN or logic-level N-FET -> 12 V lamp/LED.
constexpr uint8_t PIN_CEL = 18;

constexpr uint8_t LCD_ADDR = 0x27;  // try 0x3F if the screen stays blank
