// pins.h - ESP32-S3 pin map for the ECU simulator, default board
// ESP32-S3-DevKitC-1 N16R8 (see platformio.ini, env s3_n16r8).
//
// Kept off the S3's strapping pins (0, 3, 45, 46), USB (19, 20), the
// flash/PSRAM bus (26-37, plus 35-37 for octal PSRAM on the N16R8) and the
// UART0 console (43, 44). I2C and the encoders match the cluster trainer,
// so the LCD harness and encoder wiring carry over.
//
// Run button and LEDs: one momentary button cycles OFF -> KOEO -> KOER
// -> OFF, like a push-to-start car and the ATech trainers. Three
// individual LEDs show the state: red = KOEO, green = KOER, both off =
// key off (red during the ~0.9 s crank, green once running). All three
// are active-low: anode to 3.3 V, cathode via a resistor to the GPIO
// (330 ohm red and green, 220 ohm yellow as built), LOW = on, HIGH =
// off. The GPIO sinks about 3-5 mA per LED.
// GPIO 21 and 47 are on the DevKitC outer headers; on the SuperMini
// they are back pads, not the side headers. GPIO 16 (the old start
// button) is now spare.
#pragma once
#include <stdint.h>

constexpr uint8_t PIN_SDA = 8;           // 20x4 LCD (PCF8574 backpack)
constexpr uint8_t PIN_SCL = 9;

// Encoders: A, B to GPIO, C (middle) to ground; push switch to GPIO + ground.
// As built: 5.1k external pull-ups to the 3.3 V rail and 0.1 uF debounce
// caps to ground, resistor from the pin to 3.3 V, cap from the same pin
// to ground. Ten of each in total: eight for the encoder A and B lines,
// plus two for the implemented push switches (profile push, run push).
// A and B are swapped in hardware (Dec 10, 2026): the encoder's A wire
// goes to the GPIO listed as B below, and vice versa. The pin numbers
// below are the swapped GPIO numbers, so turning an encoder clockwise
// still increases its value, as before.
constexpr uint8_t PIN_PROF_A = 7,  PIN_PROF_B = 6,  PIN_PROF_BTN = 10;  // profile select
constexpr uint8_t PIN_ECT_A = 2,   PIN_ECT_B = 1;                       // coolant temp
constexpr uint8_t PIN_APP_A = 12,  PIN_APP_B = 11;                      // accelerator pedal
constexpr uint8_t PIN_VSS_A = 14,  PIN_VSS_B = 13;                      // vehicle speed

// Run button: single momentary to ground (closed = pressed). INPUT_PULLUP.
constexpr uint8_t PIN_RUN_BTN = 15;

// Run-state LEDs: three individual LEDs, active-low. Anode to 3.3 V,
// cathode via a 330 ohm resistor to the GPIO. LOW = on, HIGH = off.
// Red = KOEO, green = KOER, both off = key off.
constexpr uint8_t PIN_RUN_RED = 21;
constexpr uint8_t PIN_RUN_GREEN = 47;

constexpr uint8_t PIN_CAN_TX = 4;   // SN65HVD230 D
constexpr uint8_t PIN_CAN_RX = 5;   // SN65HVD230 R

// DLC pin 16 high-side switch, as built: IRF4905 P-channel MOSFET
// driven by a BC548 NPN transistor. BC548 emitter to ground, collector
// through about 1k to the IRF4905 gate, 10k pull-up from gate to 12 V
// so it stays off at boot, GPIO 17 to the BC548 base through about 1k.
// Do not wire GPIO 17 straight to the base with no base resistor.
// HIGH = pin 16 powered, matching the firmware. Feed pin 16 after the
// fuse and TVS. Confirm the pinout of the exact BC548 package in hand
// before wiring; do not assume the leg order from the part number alone.
constexpr uint8_t PIN_DLC16 = 17;

// CEL: yellow panel LED, not a 12 V lamp. Anode to 3.3 V, cathode via
// a 220 ohm resistor to GPIO 18 as built (330 ohm was too dim; do not
// go below 150 ohm). LOW = on, HIGH = off. Direct drive, no transistor.
// The GPIO sinks about 5 mA when on.
constexpr uint8_t PIN_CEL = 18;

constexpr uint8_t LCD_ADDR = 0x27;  // try 0x3F if the screen stays blank

// Onboard addressable RGB LED, used as the access-point client
// indicator (amber blink = AP up, nobody joined; solid green = a
// client is connected). DevKitC-1 revisions disagree on the data pin:
// v1.1 uses GPIO 38, the initial version and most clones use GPIO 48.
// Neither pin is used by anything else in this build, so the firmware
// drives both with the same data and whichever one the board wired to
// the LED lights it. On the YD-ESP32-S3 clone as built, the LED is
// not connected until the solder-jumper pads marked RGB beside it are
// bridged; that connects GPIO 48 to the LED data input (Greg spotted
// the pads Dec 20, 2026). The IN-OUT pads on the other side configure
// the 5V header pin as a USB 5V output; leave those open in this
// build, where the buck converter feeds 5V in. Not to be confused
// with the small green TX LED
// beside the red power LED: that one is driven by the CH343 USB-UART
// bridge and flashes with the diagnostic serial log during CAN
// traffic, which is how this LED got noticed on Dec 20, 2026.
constexpr uint8_t PIN_RGB_LED_A = 38;
constexpr uint8_t PIN_RGB_LED_B = 48;
