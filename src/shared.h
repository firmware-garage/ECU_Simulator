// shared.h - what the CAN task, the UI task and the web server share.
//
// Rule: only the CAN task touches the Simulator object's state machine.
// Everyone else posts a Cmd and reads the Status snapshot the CAN task
// publishes every 100 ms. g_simMux guards the snapshot and the glitch frame
// buffer; the CAN receive path never takes it, so a slow web request can't
// push a response past P2.
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include "simulator.h"

enum class CmdType : uint8_t {
  SelectProfile,  // a = slot
  Key,            // a = 0/1
  Start,
  Stall,
  App,            // f = %, a = 1 hold
  Vss,            // f = km/h
  Ect,            // f = C
  Fuel,           // f = %
  Ambient,        // f = C
  Fault,          // a = index, b = on
  Clear,          // a = module index, 255 = all
  GlitchMode,     // a = 0 off, 1 random, 2 script
  GlitchPlay,     // a = 0/1
  GlitchStep,     // a = +1 / -1 (as int8)
  GlitchSeek,     // a = frame index
  Setting,        // a = which, f = value
  Regen,          // instructor-page service regen request
};

enum SettingId : uint8_t { SET_DRIVE_CYCLE = 0, SET_QUICK_TRIPS, SET_KEYOFF_SILENT, SET_PIN16_OFF, SET_GLITCH_RATE };

struct Cmd {
  CmdType type;
  int32_t a = 0, b = 0;
  float f = 0;
};

struct ModuleStatus {
  char acronym[6];
  uint16_t respId;
  bool online, mil;
  uint8_t pid01[4];
  uint8_t nPend, nConf, nPerm;
  uint16_t pend[obdsim::kMaxCodes], conf[obdsim::kMaxCodes], perm[obdsim::kMaxCodes];
  bool ffValid;
  uint16_t ffDtc;
};

struct FaultStatus {
  bool active;
  uint8_t triggers;
};

struct Status {
  uint8_t slot;
  bool changing;           // vehicle change in progress (pin 16 off)
  uint16_t changeLeftMs;
  bool keyOn, running, cranking, cel;
  bool stallWarn;          // impending idle stall: flicker red/green run LEDs
  float app, vss, ectKnob, fuel, ambient;
  float rpm, ect, mapKpa, mafGs, o2v, stft, loadPct, moduleV, boostKpa;
  bool diesel, glowLamp;
  bool regenActive; float regenSecLeft, sootPct;
  uint8_t nModules;
  ModuleStatus mod[obdsim::kMaxModules];
  uint8_t nFaults;
  FaultStatus fault[obdsim::kMaxFaults];
  float dcProgress, permProgress;
  uint8_t glitchMode;
  bool glitchPlaying;
  uint16_t glitchIdx, glitchCount;
  obdsim::Settings settings;
  uint32_t rx, tx, busErrors;   // rx = OBD frames only (7DF / 7E0-7E7, after the ID filter)
  bool busOff;
  // CAN diagnostics, Dec 14, 2026: the scan tool would not communicate
  // even though a clean 0-3.3 V signal was present on the ESP RX pin,
  // and rx/tx/errors all stayed at zero. These fields separate "TWAI
  // never started" from "frames received but discarded by the ID
  // filter" from "TWAI running, bus faulting", on the instructor page.
  uint32_t rxAll;               // every frame TWAI received, before the ID filter
  uint32_t lastRxId;            // last frame received, any ID; valid if rxAll > 0
  uint8_t lastRxDlc;
  bool lastRxExtd, lastRxRtr;
  uint8_t lastRxData[8];
  uint32_t last08Id; uint8_t last08Dlc; uint8_t last08Data[8];  // last Mode 08 request seen
  bool twaiRunning;             // driver installed and started, per firmware
  int32_t twaiStartErr;         // esp_err_t of last twaiStart attempt; 0 = ESP_OK, -1 = not attempted yet
  uint32_t twaiAttempts;        // twaiStart attempts since boot, including retries
  uint8_t twaiState;            // twai_state_t: 0 stopped, 1 running, 2 bus-off, 3 recovering; 255 = unknown
  uint32_t twaiTxErrCnt, twaiRxErrCnt, twaiBusErrCnt, twaiRxMissed, twaiTxFailed;
  // Last transmitted frame, Dec 14, 2026: the Autel ACKed responses at
  // the CAN layer and still would not lock onto 11-bit 500 kbps, so the
  // actual response bytes need to be visible, not just a tx count.
  uint32_t lastTxId;            // valid if tx > 0
  uint8_t lastTxDlc;
  bool lastTxOk;                // twai_transmit accepted the frame
  uint8_t lastTxData[8];
};

extern QueueHandle_t g_cmdQ;
extern SemaphoreHandle_t g_simMux;
extern Status g_status;
extern obdsim::Simulator g_sim;   // frame buffer reads only, under g_simMux
extern bool g_placeholderPassword;

inline void postCmd(CmdType t, int32_t a = 0, int32_t b = 0, float f = 0) {
  Cmd c;
  c.type = t; c.a = a; c.b = b; c.f = f;
  xQueueSend(g_cmdQ, &c, 0);
}

void webBegin();
void webLoop();

// Diagnostic log to both serial ports. With ARDUINO_USB_CDC_ON_BOOT=1,
// Serial is the native USB CDC port and Serial0 is UART0 through the
// USB-to-UART bridge (CH343 on the DevKitC-1). Greg's Dec 14, 2026
// serial capture was on the bridge port, COM5, and showed only ESP
// error logs, none of the [CAN] Serial lines, because those went to
// the other USB connector. Logging to both means whichever cable is
// plugged in shows the diagnostics.
void diagLogf(const char* fmt, ...);
