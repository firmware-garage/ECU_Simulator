// pins.h - ESP32-S3 pin map for the ECU simulator, default board
// ESP32-S3-DevKitC-1 N16R8 (see platformio.ini, env s3_n16r8).
//
// Kept off the S3's strapping pins (0, 3, 45, 46), USB (19, 20), the
// flash/PSRAM bus (26-37, plus 35-37 for octal PSRAM on the N16R8) and the
// UART0 console (43, 44). I2C and the encoders match the cluster trainer,
// so the LCD harness and encoder wiring carry over.
//
// Run button and LEDs: one momentary button cycles OFF -> KOEO -> KOER
// -> OFF, like a push-to-start car and the ATech trainers. The bicolor
// LED shows the state: off = key off, red = KOEO, green = KOER (red
// during the ~0.9 s crank, green once running). GPIO 21 and 47 are on the
// DevKitC outer headers; on the SuperMini they are back pads, not the
// side headers. GPIO 16 (the old start button) is now spare.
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

// Run button: single momentary to ground (closed = pressed). INPUT_PULLUP.
constexpr uint8_t PIN_RUN_BTN = 15;

// Run-state LED: 3-lead common-cathode red/green bicolor LED, cathode to
// ground, each anode via a 330 ohm resistor to its GPIO. HIGH = that
// colour on. Red = KOEO, green = KOER, both off = key off.
constexpr uint8_t PIN_RUN_RED = 21;
constexpr uint8_t PIN_RUN_GREEN = 47;

constexpr uint8_t PIN_CAN_TX = 4;   // SN65HVD230 D
constexpr uint8_t PIN_CAN_RX = 5;   // SN65HVD230 R

// DLC pin 16 high-side switch: GPIO -> N-FET gate (10k pull-down on the gate)
// -> pulls the P-FET gate low (10k pull-up to 12 V). HIGH = pin 16 powered.
// Both pulls hold it OFF while the S3 boots.
constexpr uint8_t PIN_DLC16 = 17;

// CEL: yellow panel LED, not a 12 V lamp. GPIO -> 330 ohm -> LED anode,
// LED cathode to ground. HIGH = on. Direct drive, no transistor.
constexpr uint8_t PIN_CEL = 18;

constexpr uint8_t LCD_ADDR = 0x27;  // try 0x3F if the screen stays blank
