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
  float app, vss, ectKnob, fuel, ambient;
  float rpm, ect, mapKpa, mafGs, o2v, stft, loadPct, moduleV, boostKpa;
  bool diesel, glowLamp;
  uint8_t nModules;
  ModuleStatus mod[obdsim::kMaxModules];
  uint8_t nFaults;
  FaultStatus fault[obdsim::kMaxFaults];
  float dcProgress, permProgress;
  uint8_t glitchMode;
  bool glitchPlaying;
  uint16_t glitchIdx, glitchCount;
  obdsim::Settings settings;
  uint32_t rx, tx, busErrors;
  bool busOff;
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
