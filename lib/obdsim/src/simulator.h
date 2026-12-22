// simulator.h - one simulated car: live-data model, DTC tiers, readiness,
// and the OBD server (ISO 15765-4 / ISO-TP) for every module in the profile.
//
// Threading: the whole object belongs to ONE task (the CAN task on core 1 in
// the firmware). The web page and LCD never call into it directly; they post
// commands to a queue that the CAN task drains, and read a snapshot the CAN
// task publishes. That way nothing here needs a lock and a slow web request
// can never delay a CAN response past P2 (50 ms).
#pragma once
#include "obdsim.h"

namespace obdsim {

constexpr uint8_t kMaxModules = 4;
constexpr uint8_t kMaxFaults = 10;
constexpr uint8_t kMaxCodes = 10;
constexpr uint16_t kMaxResp = 512;
constexpr uint16_t kGlitchFrames = 600;     // 30 s at 20 frames/s (~250 kB: lives in PSRAM)
constexpr uint32_t kGlitchFrameMs = 50;

struct CodeEntry {
  uint16_t code;
  bool mil;          // this confirmed code commands the MIL
  PermClear pc;
};

struct CodeList {
  CodeEntry e[kMaxCodes];
  uint8_t n = 0;
  int find(uint16_t c) const;
  bool has(uint16_t c) const { return find(c) >= 0; }
  void add(uint16_t c, bool mil, PermClear pc);
  void remove(uint16_t c);
  void clear() { n = 0; }
};

struct ModuleRt {
  CodeList pending, confirmed, permanent;
  bool ffValid = false;
  uint16_t ffDtc = 0;
  LiveState ff;
  uint8_t incB = 0, incD = 0;   // 1 = monitor incomplete
};

struct FaultRt {
  bool active = false;
  uint32_t heldMs = 0;     // five-second-rule timer
  uint8_t triggers = 0;    // 0 none, 1 pending, 2 confirmed
  uint32_t lastTrip = 0xFFFFFFFF;
  bool checkedThisCycle = false;
};

enum class GlitchMode : uint8_t { Off = 0, Random = 1, Script = 2 };

struct Settings {
  uint16_t driveCycleSec = 180;   // bench drive cycle length (real ones are 10-20 min)
  bool quickTrips = true;         // continuous faults: 2nd trigger after another 5 s instead of a new start
  bool keyOffSilent = true;       // key off: no module answers (pin 16 still powered)
  uint8_t pin16OffSec = 5;        // vehicle change: how long DLC pin 16 is dropped
  float glitchRatePerMin = 6;     // random mode, average glitches per minute
};

// Internal state of the model filters (kept out of LiveState so a freeze
// frame copy is purely "what the tool sees").
struct ModelCtx {
  float phase = 0, rpmF = 0, keyOnSec = 0, runSec = 0, crankLeft = 0, glowSec = 0;
};

struct ModelIn {
  bool keyOn, running, cranking;
  float app, vss, ectEngine, fuel, ambient;
  bool mafIatFault, purgeFault, kamLost, ectFault;
  bool leanFault = false;
  bool boostFault = false;
  bool ebpSkew = false;   // Effect::EbpSkew active
  bool fuelPressHigh = false;   // Effect::FuelPressHigh active
  bool stallWarn = false;   // impending idle stall: rpm sagging, LEDs flicker
  bool regenActive = false; // Mode 08 DPF service regen running
  float sootPct = 72.2f;    // DPF soot load %
  float keyOnSec, runSec;
};

// The live-data model, exposed so the glitch script and the tests can run it.
void stepModel(LiveState& s, ModelCtx& m, const Profile& p, const ModelIn& in, float dt);

class Simulator {
 public:
  using TxFn = bool (*)(const CanFrame&, void* ctx);
  using LogFn = void (*)(const CanFrame&, bool tx, void* ctx);
  using AllocFn = void* (*)(size_t);

  Simulator();
  void setTx(TxFn fn, void* ctx) { tx_ = fn; txCtx_ = ctx; }
  void setLog(LogFn fn, void* ctx) { log_ = fn; logCtx_ = ctx; }
  void setAllocator(AllocFn fn) { alloc_ = fn; }

  bool loadProfile(uint8_t slot, uint32_t nowMs);   // stock state of that car
  void onFrame(const CanFrame& f, uint64_t nowUs);  // every received frame
  void poll(uint64_t nowUs);                        // ISO-TP consecutive frames; call often
  void tick(uint32_t nowMs);                        // model + DTC logic; call every 10-50 ms

  // operator controls (what a tech controls in a real car)
  void setKey(bool on, uint32_t nowMs);
  void start(uint32_t nowMs);
  void stall();
  void setApp(float pct, uint32_t nowMs, bool hold = false);
  void setVss(float kph) { vssKnob_ = clampf(kph, 0, 200); }
  void setEct(float c) { ectKnob_ = clampf(c, -40, 130); }
  void setFuel(float pct) { fuelKnob_ = clampf(pct, 0, 100); }
  void setAmbient(float c) { ambientKnob_ = clampf(c, -40, 60); }

  // instructor
  bool setFault(uint8_t idx, bool on);
  // Mode 08 TID $02 service regen, also reachable from the instructor
  // page (Autel generic Component Test only probes the EVAP test).
  // Returns false when enable criteria are not met.
  bool requestRegen();
  void clearCodes(int moduleIdx);   // -1 = all (what a functional Mode 04 does)

  // glitch demo
  void setGlitchMode(GlitchMode g, uint32_t nowMs);
  void glitchPlay(bool play) { playing_ = play; }
  void glitchStep(int d);
  void glitchSeek(uint16_t idx);
  GlitchMode glitchMode() const { return gmode_; }
  bool glitchPlaying() const { return playing_; }
  uint16_t glitchIndex() const { return gidx_; }
  uint16_t glitchCount() const { return gcount_; }
  const LiveState* glitchFrame(uint16_t i) const;   // i = 0 oldest

  // views
  const Profile* profile() const { return p_; }
  uint8_t slot() const { return slot_; }
  const LiveState& served() const { return served_; }  // what the bus reports now
  const LiveState& live() const { return s_; }
  const ModuleRt& moduleRt(uint8_t i) const { return mod_[i]; }
  const FaultRt& faultRt(uint8_t i) const { return frt_[i]; }
  bool moduleOnline(uint8_t i) const;
  bool milOn(uint8_t i) const;
  bool anyMil() const;
  bool celLamp() const;          // the yellow lamp on the box
  void pid01Bytes(uint8_t i, uint8_t out[4]) const;
  float driveCycleProgress() const;   // 0..1, monitors since clear
  float permCycleProgress() const;    // 0..1, toward the next permanent-code check
  bool cranking() const { return m_.crankLeft > 0; }
  bool stallWarning() const { return stallWarn_; }  // flicker the run LEDs
  bool regenActive() const { return regenLeft_ > 0; }
  float regenSecLeft() const { return regenLeft_; }
  float sootPct() const { return sootPct_; }
  float appKnob() const { return appKnob_; }
  float ectKnob() const { return ectKnob_; }
  float vssKnob() const { return vssKnob_; }
  float fuelKnob() const { return fuelKnob_; }
  float ambientKnob() const { return ambientKnob_; }
  uint32_t rxCount() const { return rxCount_; }
  uint32_t txCount() const { return txCount_; }

  Settings settings;

 private:
  struct TxSess {
    bool active = false, waitFc = false;
    // Response delay, Dec 14, 2026: the first frame of a response is
    // held for a staggered P2 delay (see sendResponse) instead of
    // going out in under a millisecond, back-to-back with the other
    // modules. pendingFirst means active is true, the response is in
    // buf, and poll() has not sent the single/first frame yet.
    bool pendingFirst = false;
    uint8_t buf[kMaxResp];
    uint16_t len = 0, pos = 0;
    uint8_t sn = 0, bs = 0, bsCnt = 0, waits = 0;
    uint32_t stminUs = 0;
    uint64_t nextUs = 0, fcDeadlineUs = 0;
  };

  static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
  void resetRuntime();
  void sendResponse(uint8_t mi, const uint8_t* data, uint16_t len, uint64_t nowUs);
  bool sendFrame(uint32_t id, const uint8_t* d, uint8_t n);
  uint16_t handleRequest(uint8_t mi, const uint8_t* req, uint8_t len, bool functional, uint8_t* out);
  bool pidSupported(uint8_t mi, uint8_t pid) const;
  bool ffPidSupported(uint8_t mi, uint8_t pid) const;
  void buildBitmap(uint8_t mi, uint8_t base, bool ff, uint8_t out[4]) const;
  uint16_t buildDtcReply(uint8_t sid, const CodeList& l, uint8_t* out) const;
  void triggerFault(uint8_t fi);
  void storeCode(uint8_t mi, uint16_t code, bool confirm, bool mil, bool perm, PermClear pc);
  bool ownerActive(uint8_t mi, uint16_t code) const;
  void onEngineStart();
  void onKeyOn();
  void updateMonitors(float dt);
  void permanentCheck();
  bool codeMonitorsComplete(uint8_t mi, uint16_t code) const;
  bool effectActive(Effect e) const;
  void buildScript();
  void recordFrame(const LiveState& s);
  void applyRandomGlitch(uint32_t nowMs);

  const Profile* p_ = nullptr;
  uint8_t slot_ = 0;
  LiveState s_, served_;
  ModelCtx m_;
  ModuleRt mod_[kMaxModules];
  FaultRt frt_[kMaxFaults];
  TxSess sess_[kMaxModules];
  TxFn tx_ = nullptr;
  void* txCtx_ = nullptr;
  LogFn log_ = nullptr;
  void* logCtx_ = nullptr;
  AllocFn alloc_ = nullptr;

  float appKnob_ = 0, vssKnob_ = 0, ectKnob_ = 20, fuelKnob_ = 50, ambientKnob_ = 20;
  bool appHold_ = false;
  uint32_t appChangedMs_ = 0, lastTickMs_ = 0;
  bool tickStarted_ = false;
  uint32_t startCount_ = 0, keyCount_ = 0;
  float startSec_ = 0, keyOnSec_ = 0;   // since last start / key-on
  float ectAtStart_ = 0;
  bool warmCounted_ = false;
  float dcSec_ = 0, permSec_ = 0;       // drive-cycle accumulators
  float runAccum_ = 0;
  float commLossSec_ = 0;
  float p1000Sec_ = 0;       // clean drive-cycle time toward clearing P1000
  float idleStallSec_ = 0;   // time at stall-prone idle (lean fault, APP<=10, VSS 0)
  float sootPct_ = 72.2f;    // Sierra DPF soot load, MEASURED trigger at load
  float regenLeft_ = 0;      // seconds left in Mode 08 service regen
  bool regenDone_ = false;   // a service regen has completed since load
  bool stallWarn_ = false;
  uint32_t rxCount_ = 0, txCount_ = 0;

  // glitch buffer
  LiveState* frames_ = nullptr;
  uint16_t gcap_ = 0, gcount_ = 0, ghead_ = 0, gidx_ = 0;
  GlitchMode gmode_ = GlitchMode::Off;
  bool playing_ = true;
  uint32_t lastFrameMs_ = 0, scriptMs_ = 0;
  uint32_t glitchUntilMs_ = 0, nextGlitchMs_ = 0;
  uint8_t glitchType_ = 0;
  float glitchValue_ = 0;
  uint32_t rng_ = 0x1424u;
  uint32_t rand32();
};

}  // namespace obdsim
