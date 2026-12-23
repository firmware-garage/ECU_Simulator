// simulator.cpp - DTC tiers, readiness, bookkeeping, ISO-TP and services.
#include "simulator.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "pid_codec.h"

namespace obdsim {

// ============================================================ CodeList ====
int CodeList::find(uint16_t c) const {
  for (uint8_t i = 0; i < n; i++)
    if (e[i].code == c) return i;
  return -1;
}
void CodeList::add(uint16_t c, bool mil, PermClear pc) {
  int i = find(c);
  if (i >= 0) { e[i].mil = e[i].mil || mil; return; }
  if (n < kMaxCodes) e[n++] = {c, mil, pc};
}
void CodeList::remove(uint16_t c) {
  int i = find(c);
  if (i < 0) return;
  for (uint8_t j = i; j + 1 < n; j++) e[j] = e[j + 1];
  n--;
}

// ============================================================ helpers =====
void dtcToString(uint16_t code, char out[6]) {
  static const char sys[4] = {'P', 'C', 'B', 'U'};
  static const char hx[] = "0123456789ABCDEF";
  out[0] = sys[code >> 14];
  out[1] = hx[(code >> 12) & 0x3];
  out[2] = hx[(code >> 8) & 0xF];
  out[3] = hx[(code >> 4) & 0xF];
  out[4] = hx[code & 0xF];
  out[5] = 0;
}

bool dtcFromString(const char* s, uint16_t* out) {
  if (!s || strlen(s) != 5) return false;
  uint16_t sys;
  switch (s[0]) {
    case 'P': case 'p': sys = 0; break;
    case 'C': case 'c': sys = 1; break;
    case 'B': case 'b': sys = 2; break;
    case 'U': case 'u': sys = 3; break;
    default: return false;
  }
  char* end;
  long v = strtol(s + 1, &end, 16);
  if (*end || v > 0x3FFF) return false;
  *out = (uint16_t)((sys << 14) | v);
  return true;
}

static int vinValue(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  static const char* L = "ABCDEFGHJKLMNPRSTUVWXYZ";
  static const int V[] = {1, 2, 3, 4, 5, 6, 7, 8, 1, 2, 3, 4, 5, 7, 9, 2, 3, 4, 5, 6, 7, 8, 9};
  for (int i = 0; L[i]; i++)
    if (L[i] == ch) return V[i];
  return -1;  // I, O, Q are never legal in a VIN
}

char vinCheckDigit(const char* v) {
  static const int W[17] = {8, 7, 6, 5, 4, 3, 2, 10, 0, 9, 8, 7, 6, 5, 4, 3, 2};
  int sum = 0;
  for (int i = 0; i < 17; i++) {
    int x = vinValue(v[i]);
    if (x < 0) return '?';
    sum += x * W[i];
  }
  int r = sum % 11;
  return r == 10 ? 'X' : (char)('0' + r);
}

bool vinValid(const char* v) { return v && strlen(v) == 17 && vinCheckDigit(v) == v[8]; }

// ============================================================ lifecycle ===
Simulator::Simulator() {}

uint32_t Simulator::rand32() {
  rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
  return rng_;
}

void Simulator::resetRuntime() {
  for (auto& m : mod_) m = ModuleRt();
  for (auto& f : frt_) f = FaultRt();
  for (auto& t : sess_) t.active = false;
  m_ = ModelCtx();
  dcSec_ = permSec_ = runAccum_ = commLossSec_ = 0;
  idleStallSec_ = 0; stallWarn_ = false; p1000Sec_ = 0;
  sootPct_ = 72.2f; regenLeft_ = 0; regenDone_ = false;
  startSec_ = keyOnSec_ = 0;
  warmCounted_ = false;
  gcount_ = ghead_ = gidx_ = 0;
  gmode_ = GlitchMode::Off;
  glitchUntilMs_ = 0;
}

bool Simulator::loadProfile(uint8_t slot, uint32_t nowMs) {
  const Profile* p = profileAt(slot);
  if (!p || !p->enabled || p->nModules == 0 || p->nModules > kMaxModules || p->nFaults > kMaxFaults)
    return false;
  p_ = p;
  slot_ = slot;
  resetRuntime();
  s_ = LiveState();
  const Calibration& c = p->cal;
  ectKnob_ = c.ectStock;
  ambientKnob_ = c.ambientStock;
  fuelKnob_ = c.fuelStock;
  appKnob_ = c.appStock;
  vssKnob_ = 0;
  appHold_ = false;

  // Stock readiness, as captured.
  for (uint8_t i = 0; i < p->nModules; i++) {
    mod_[i].incB = p->modules[i].stockIncB & p->modules[i].monBSupported;
    mod_[i].incD = p->modules[i].stockIncD & p->modules[i].monCSupported;
  }
  // Stock codes, as captured.
  for (uint8_t i = 0; i < p->nStockDtcs; i++) {
    const StockDtc& d = p->stockDtcs[i];
    bool mil = d.confirmed && (d.code >> 14) == 0;   // P codes command the MIL; U codes here don't
    if (d.pending) mod_[d.module].pending.add(d.code, false, d.permClear);
    if (d.confirmed) mod_[d.module].confirmed.add(d.code, mil, d.permClear);
    if (d.permanent) mod_[d.module].permanent.add(d.code, false, d.permClear);
  }
  if (p->stockFreezeFrame) {
    ModuleRt& m = mod_[p->stockFfModule];
    m.ff = LiveState();
    p->stockFreezeFrame(m.ff);
    m.ffValid = true;
    m.ffDtc = p->stockFfDtc;
  }
  // Stock fault toggles. A fault that is ON and already has its code
  // confirmed starts at trigger count 2, so it doesn't re-mature.
  for (uint8_t i = 0; i < p->nStockFaultsOn; i++) {
    for (uint8_t f = 0; f < p->nFaults; f++) {
      if (strcmp(p->faults[f].id, p->stockFaultsOn[i]) == 0) {
        frt_[f].active = true;
        const FaultDef& fd = p->faults[f];
        bool conf = fd.nDtc && mod_[fd.module].confirmed.has(fd.dtcs[0]);
        frt_[f].triggers = conf ? 2 : 0;
        frt_[f].lastTrip = 0;
      }
    }
  }
  // Bookkeeping, as captured.
  s_.timeSinceStartS = p->book.timeSinceStartS;
  s_.distMilKm = p->book.distMilKm;
  s_.distClearKm = p->book.distClearKm;
  s_.warmups = p->book.warmups;
  s_.minClear = p->book.minClear;
  s_.minMil = p->book.minMil;
  s_.engineRunS = p->book.engineRunS;
  s_.idleRunS = p->book.idleRunS;

  // Glitch buffer: allocated once (PSRAM-friendly allocator if given).
  if (!frames_) {
    size_t bytes = sizeof(LiveState) * kGlitchFrames;
    frames_ = (LiveState*)(alloc_ ? alloc_(bytes) : malloc(bytes));
    gcap_ = frames_ ? kGlitchFrames : 0;
  }

  // Boot state: key on, engine per profile (stock captures were KOER).
  s_.keyOn = true;
  keyCount_++;
  s_.running = false;
  tickStarted_ = false;
  if (c.stockRunning) {
    s_.running = true;
    startCount_++;
    startSec_ = (float)p->book.timeSinceStartS;
    ectAtStart_ = ectKnob_;
    warmCounted_ = true;  // the capture's own warm-up is already in PID 30
    for (uint8_t f = 0; f < p->nFaults; f++)
      if (frt_[f].active) { frt_[f].checkedThisCycle = true; frt_[f].lastTrip = startCount_; }
  }
  ModelIn in{};
  in.keyOn = true; in.running = s_.running; in.cranking = false;
  in.app = appKnob_; in.vss = 0; in.ectEngine = ectKnob_; in.fuel = fuelKnob_; in.ambient = ambientKnob_;
  in.keyOnSec = 10; in.runSec = startSec_;
  in.ectFault = effectActive(Effect::EctOpenHigh);
  in.mafIatFault = effectActive(Effect::MafIatUnplugged);
  in.purgeFault = effectActive(Effect::PurgeOpen);
  in.kamLost = effectActive(Effect::KamLost);
  in.leanFault = effectActive(Effect::LeanBanks);
  in.boostFault = effectActive(Effect::Underboost);
  in.ebpSkew = effectActive(Effect::EbpSkew);
  in.fuelPressHigh = effectActive(Effect::FuelPressHigh);
  // run the model a few seconds so filtered values settle on the idle capture
  for (int i = 0; i < 300; i++) stepModel(s_, m_, *p, in, 0.05f);
  if (s_.running && !c.catFixed) s_.catC[0] = s_.catC[1] = c.catIdleC;   // a warm car's cat is already hot
  if (p->diesel && s_.running) {   // same for the diesel temperature sensors
    const DieselCal& d = *p->diesel;
    for (int i = 0; i < 3; i++) s_.iatSensC[i] = d.iatSens[i];
    for (int i = 0; i < 2; i++) { s_.cacC[i] = d.cac[i]; s_.egrTempC[i] = d.egrTemp[i]; }
    for (int i = 0; i < 4; i++) s_.egtC[i] = d.egt[i];
  }
  s_.timeSinceStartS = p->book.timeSinceStartS;
  served_ = s_;
  lastTickMs_ = nowMs;
  return true;
}

bool Simulator::effectActive(Effect e) const {
  if (!p_) return false;
  for (uint8_t i = 0; i < p_->nFaults; i++)
    if (frt_[i].active && p_->faults[i].effect == e) return true;
  return false;
}

bool Simulator::moduleOnline(uint8_t i) const {
  if (!p_ || i >= p_->nModules) return false;
  if (!s_.keyOn && settings.keyOffSilent) return false;
  if (i == 0 && effectActive(Effect::EcmOffline)) return false;
  return true;
}

bool Simulator::milOn(uint8_t i) const {
  const CodeList& c = mod_[i].confirmed;
  for (uint8_t k = 0; k < c.n; k++)
    if (c.e[k].mil) return true;
  return false;
}

bool Simulator::anyMil() const {
  if (!p_) return false;
  for (uint8_t i = 0; i < p_->nModules; i++)
    if (milOn(i)) return true;
  return false;
}

bool Simulator::celLamp() const {
  if (!s_.keyOn) return false;
  if (!s_.running) return true;   // KOEO bulb check
  return anyMil();
}

// PID 01: A = MIL bit7 | confirmed emission DTC count; B = continuous monitors
// (supported bits 0-2, incomplete bits 4-6) + bit3 compression; C supported
// non-continuous; D incomplete non-continuous.
void Simulator::pid01Bytes(uint8_t i, uint8_t out[4]) const {
  const ModuleDef& m = p_->modules[i];
  uint8_t count = 0;
  const CodeList& c = mod_[i].confirmed;
  for (uint8_t k = 0; k < c.n; k++)
    if ((c.e[k].code >> 14) == 0) count++;   // the Versa TCM's U codes don't count (MEASURED)
  out[0] = (milOn(i) ? 0x80 : 0) | (count & 0x7F);
  out[1] = (m.monBSupported & 0x07) | (p_->compression ? 0x08 : 0) | ((mod_[i].incB & 0x07) << 4);
  out[2] = m.monCSupported;
  out[3] = mod_[i].incD & m.monCSupported;
}

// ============================================================ operator ====
void Simulator::setKey(bool on, uint32_t) {
  if (on == s_.keyOn) return;
  s_.keyOn = on;
  if (on) {
    keyCount_++;
    keyOnSec_ = 0;
    m_.keyOnSec = 0;
    onKeyOn();
  } else {
    s_.running = false;
    m_.crankLeft = 0;
    stallWarn_ = false; idleStallSec_ = 0;
    for (auto& t : sess_) t.active = false;
  }
}

void Simulator::start(uint32_t) {
  if (!p_ || s_.running) return;
  if (!s_.keyOn) setKey(true, 0);
  // Crank time is per profile (0.9 s normally); a cam sensor fault
  // stretches it to 5 s while the ECM syncs on crank alone.
  m_.crankLeft = effectActive(Effect::CamSensorFault) ? 5.0f : p_->crankSec;
}

void Simulator::stall() { s_.running = false; m_.crankLeft = 0; stallWarn_ = false; idleStallSec_ = 0; }

void Simulator::setApp(float pct, uint32_t nowMs, bool hold) {
  appKnob_ = clampf(pct, 0, 100);
  appHold_ = hold;
  appChangedMs_ = nowMs;
}

bool Simulator::setFault(uint8_t idx, bool on) {
  if (!p_ || idx >= p_->nFaults) return false;
  FaultRt& f = frt_[idx];
  if (f.active == on) return true;
  f.active = on;
  f.heldMs = 0;
  p1000Sec_ = 0;   // any toggle change restarts the clean drive cycle
  if (on && p_->faults[idx].blocksCcm)
    mod_[p_->faults[idx].module].incB |= 0x04;   // CCM incomplete right away
  if (on) f.checkedThisCycle = false;   // start/key-on checks run at the next cycle
  return true;
}

// Mode 04 semantics (J1979): erase confirmed + pending codes, freeze frame,
// MIL, distance/time since clear and MIL counters, reset monitors to
// incomplete. Permanent codes are NOT erased: only a passing monitor can.
void Simulator::clearCodes(int mi) {
  if (!p_) return;
  for (uint8_t i = 0; i < p_->nModules; i++) {
    if (mi >= 0 && i != mi) continue;
    ModuleRt& m = mod_[i];
    m.pending.clear();
    m.confirmed.clear();
    m.ffValid = false;
    m.ffDtc = 0;
    m.incB = p_->modules[i].clearIncB & p_->modules[i].monBSupported;
    m.incD = p_->modules[i].monCSupported;
  }
  if (mi <= 0) {   // ECM bookkeeping
    s_.distMilKm = 0; s_.distClearKm = 0; s_.warmups = 0; s_.minClear = 0; s_.minMil = 0;
    dcSec_ = 0;
  }
  // P1000 readiness (Versa, Greg Dec 19, 2026): clearing codes sets
  // P1000 (confirmed, no MIL) and every supported ECM monitor goes
  // incomplete. It clears only after a completed drive cycle with
  // no fault toggles active - see updateMonitors.
  if (p_->p1000OnClear && mi <= 0) {
    ModuleRt& ecm = mod_[0];
    ecm.incB = p_->modules[0].monBSupported & 0x07;
    ecm.incD = p_->modules[0].monCSupported;
    ecm.confirmed.add(P(0x1000), false, PermClear::DriveCycle);
    p1000Sec_ = 0;
  }
  for (uint8_t f = 0; f < p_->nFaults; f++) {
    const FaultDef& fd = p_->faults[f];
    if (mi >= 0 && fd.module != mi) continue;
    frt_[f].triggers = 0;
    frt_[f].heldMs = 0;
    frt_[f].checkedThisCycle = false;   // a start/key-on fault re-matures from the next cycle
    frt_[f].lastTrip = 0xFFFFFFFF;
  }
}

// ============================================================ DTC tiers ===
void Simulator::storeCode(uint8_t mi, uint16_t code, bool confirm, bool mil, bool perm, PermClear pc) {
  ModuleRt& m = mod_[mi];
  m.pending.add(code, false, pc);
  if (!m.ffValid) {   // first code to mature captures freeze frame 0
    m.ff = served_;
    m.ffValid = true;
    m.ffDtc = code;
  }
  if (confirm) {
    m.confirmed.add(code, mil, pc);
    if (perm) m.permanent.add(code, false, pc);
  }
}

// One fault "trigger" = the ECU's test failed once. 1st: pending + freeze
// frame. 2nd: confirmed (MIL if it requests it) + permanent. That's the
// two-trip logic compressed so a whole life fits in a class period.
void Simulator::triggerFault(uint8_t fi) {
  const FaultDef& f = p_->faults[fi];
  FaultRt& r = frt_[fi];
  if (r.triggers < 2) r.triggers++;
  bool confirm = r.triggers >= 2;
  if (f.trigger == Trigger::CommLoss) confirm = true;   // U codes in the Versa TCM: stored straight away
  for (uint8_t k = 0; k < f.nDtc; k++)
    storeCode(f.module, f.dtcs[k], confirm, f.requestsMil, f.requestsMil || f.trigger == Trigger::CommLoss, f.permClear);
  if (confirm && f.milProxyModule >= 0)   // TCM fault asks the ECM to light the MIL (P0700)
    storeCode((uint8_t)f.milProxyModule, f.milProxyDtc, true, true, true, PermClear::DriveCycle);
}

bool Simulator::ownerActive(uint8_t mi, uint16_t code) const {
  for (uint8_t f = 0; f < p_->nFaults; f++) {
    const FaultDef& fd = p_->faults[f];
    if (!frt_[f].active) continue;
    for (uint8_t k = 0; k < fd.nDtc; k++)
      if (fd.module == mi && fd.dtcs[k] == code) return true;
    if (fd.milProxyModule == mi && fd.milProxyDtc == code) return true;
  }
  return false;
}

void Simulator::onKeyOn() {
  for (uint8_t f = 0; f < p_->nFaults; f++)
    if (p_->faults[f].trigger == Trigger::AtKeyOn) frt_[f].checkedThisCycle = false;
  // Versa TCM rule (MEASURED behaviour): permanent U codes clear on the next
  // key cycle with the ECM talking.
  if (!effectActive(Effect::EcmOffline)) {
    for (uint8_t i = 0; i < p_->nModules; i++) {
      CodeList& pl = mod_[i].permanent;
      for (int k = pl.n - 1; k >= 0; k--)
        if (pl.e[k].pc == PermClear::KeyCycle && !ownerActive(i, pl.e[k].code)) pl.remove(pl.e[k].code);
    }
  }
  commLossSec_ = 0;
}

void Simulator::onEngineStart() {
  startCount_++;
  startSec_ = 0;
  ectAtStart_ = ectKnob_;
  warmCounted_ = false;
  s_.timeSinceStartS = 0;
  for (uint8_t f = 0; f < p_->nFaults; f++) {
    FaultRt& r = frt_[f];
    if (p_->faults[f].trigger == Trigger::AfterStart) r.checkedThisCycle = false;
    if (p_->faults[f].trigger == Trigger::Continuous) r.heldMs = 0;
    // A trip with the fault gone erases its pending entry (and a code that
    // only reached pending starts over). Confirmed codes stay stored.
    if (!r.active) {
      const FaultDef& fd = p_->faults[f];
      for (uint8_t k = 0; k < fd.nDtc; k++) mod_[fd.module].pending.remove(fd.dtcs[k]);
      if (r.triggers == 1) r.triggers = 0;
    }
  }
}

// ============================================================ readiness ===
// Drive cycle on the bench: running, ECT >= 70 C, vehicle speed > 0. Time
// accumulates (it pauses, it doesn't reset, when conditions drop out).
// Monitors complete in a fixed order at fractions of settings.driveCycleSec
// - roughly the order a real OBD-II car finishes them.
struct MonStep { float frac; bool byteB; uint8_t bit; };
static const MonStep kSpark[] = {
    {0.05f, true, 0x01},  // misfire
    {0.15f, false, 0x40}, // O2 heater
    {0.20f, true, 0x02},  // fuel system
    {0.40f, false, 0x20}, // O2 sensor
    {0.55f, false, 0x80}, // EGR/VVT
    {0.80f, false, 0x01}, // catalyst
    {0.85f, false, 0x02}, // heated cat
    {0.90f, false, 0x08}, // secondary air
    {0.95f, false, 0x10}, // A/C (reserved on most)
    {1.00f, false, 0x04}, // EVAP
};
static const MonStep kComp[] = {
    {0.05f, true, 0x01}, {0.20f, true, 0x02},
    {0.30f, false, 0x20},  // exhaust gas sensor
    {0.40f, false, 0x08},  // boost pressure
    {0.50f, false, 0x80},  // EGR/VVT
    {0.80f, false, 0x02},  // NOx/SCR
    {0.90f, false, 0x01},  // NMHC cat
    {1.00f, false, 0x40},  // PM filter
};

void Simulator::updateMonitors(float dt) {
  bool cond = s_.running && s_.ectC >= 70.0f && s_.vssKph > 0.5f;
  if (!cond) return;
  float len = settings.driveCycleSec ? (float)settings.driveCycleSec : 180.0f;
  dcSec_ += dt;
  permSec_ += dt;
  float frac = dcSec_ / len;
  uint8_t blockC = 0;
  bool blockFuel = false, blockCcm = false, blockMisfire = false, anyFault = false;
  for (uint8_t f = 0; f < p_->nFaults; f++)
    if (frt_[f].active) {
      anyFault = true;
      blockC |= p_->faults[f].blocksMonC;
      blockFuel |= p_->faults[f].blocksFuelMon;
      blockCcm |= p_->faults[f].blocksCcm;
    }
  // Any code stored at least as pending blocks its own monitor
  // (Greg, Dec 20, 2026), on top of the active-toggle blocks above:
  // a monitor cannot complete while its test is failing. P0299
  // blocks CCM and catalyst; P0171/P0174 block fuel system and
  // catalyst; EVAP codes block EVAP.
  bool evapCode = false;
  for (uint8_t i = 0; i < p_->nModules; i++) {
    const CodeList* lists[2] = {&mod_[i].pending, &mod_[i].confirmed};
    for (int li = 0; li < 2; li++)
      for (uint8_t k = 0; k < lists[li]->n; k++) {
        uint16_t c = lists[li]->e[k].code;
        if ((c & 0xC000) != 0) continue;              // P codes only
        uint16_t n = c & 0x3FFF;
        if (n == 0x0299 || n == 0x0234) { blockCcm = true; blockC |= 0x01; }
        if (n == 0x0171 || n == 0x0172 || n == 0x0174 || n == 0x0175) { blockFuel = true; blockC |= 0x01; }
        if (n >= 0x0300 && n <= 0x0312) blockMisfire = true;
        if (n == 0x0420 || n == 0x0430) blockC |= 0x01;
        if ((n >= 0x0440 && n <= 0x0457) || n == 0x0496 || n == 0x0497) evapCode = true;
        if (n >= 0x0400 && n <= 0x0409) blockC |= 0x80;   // EGR/VVT
        if ((n >= 0x0130 && n <= 0x0167)) blockC |= 0x20; // O2 sensor
        if ((n >= 0x0030 && n <= 0x0038) || (n >= 0x0050 && n <= 0x0058)) blockC |= 0x40;  // O2 heater
      }
  }
  // EVAP completes only with fuel 15-85% and no EVAP code pending
  // or confirmed (Greg, Dec 20, 2026).
  bool evapOk = !evapCode;
  if (p_->evapFuelMax > 0 && (s_.fuelLevelPct < p_->evapFuelMin || s_.fuelLevelPct > p_->evapFuelMax)) evapOk = false;
  const MonStep* st = p_->compression ? kComp : kSpark;
  size_t n = p_->compression ? sizeof(kComp) / sizeof(kComp[0]) : sizeof(kSpark) / sizeof(kSpark[0]);
  for (uint8_t i = 0; i < p_->nModules; i++) {
    ModuleRt& m = mod_[i];
    for (size_t k = 0; k < n; k++) {
      if (frac < st[k].frac) continue;
      if (st[k].byteB) {
        if (st[k].bit == 0x02 && blockFuel) continue;
        if (st[k].bit == 0x01 && blockMisfire) continue;
        m.incB &= ~st[k].bit;
      } else {
        if (blockC & st[k].bit) continue;
        if (!p_->compression && st[k].bit == 0x04 && !evapOk) continue;
        m.incD &= ~st[k].bit;
      }
    }
    // CCM completes as soon as the engine runs, unless a fault
    // (P0340) is holding it incomplete.
    if (blockCcm && i == 0) m.incB |= 0x04;
    else m.incB &= ~0x04;
  }
  // P1000: clears only after a completed drive cycle with no fault
  // toggles active AND every supported ECM monitor actually
  // complete. Time alone is not enough: driving at 10% fuel holds
  // EVAP incomplete, so P1000 stays until fuel is in the 15-85%
  // window and the EVAP monitor runs (Greg, Dec 20, 2026). Time
  // only accumulates while no toggle is on, and any toggle change
  // or code clear restarts the count.
  if (p_->p1000OnClear && mod_[0].confirmed.has(P(0x1000))) {
    if (!anyFault) p1000Sec_ += dt;
    bool monitorsComplete = (mod_[0].incB & 0x07) == 0 &&
                            (mod_[0].incD & p_->modules[0].monCSupported) == 0;
    if (!anyFault && p1000Sec_ >= len && monitorsComplete) {
      mod_[0].confirmed.remove(P(0x1000));
      mod_[0].pending.remove(P(0x1000));
      p1000Sec_ = 0;
    }
  }
  // Permanent-code check at each full drive cycle, and also the
  // moment every ECM monitor completes, so a code whose monitor was
  // held (EVAP at low fuel) erases as soon as that monitor runs
  // instead of waiting out another whole cycle.
  bool allComplete = (mod_[0].incB & 0x07) == 0 &&
                     (mod_[0].incD & p_->modules[0].monCSupported) == 0;
  if (permSec_ >= len || allComplete) {
    if (permSec_ >= len) permSec_ = 0;
    permanentCheck();
  }
}

// Per-code permanent erasure gating (Greg, Dec 20, 2026): a
// permanent code erases only once the monitor that owns it has
// actually run and completed, not on elapsed drive time alone.
// P0299 waits for CCM + catalyst, lean codes for fuel system +
// catalyst, EVAP codes for EVAP; anything unmapped waits for CCM,
// the continuous monitor. An unrelated incomplete monitor does not
// hold up an erasure.
bool Simulator::codeMonitorsComplete(uint8_t mi, uint16_t code) const {
  const ModuleRt& m = mod_[mi];
  auto bDone = [&](uint8_t bit) { return (m.incB & bit) == 0; };
  auto dDone = [&](uint8_t bit) {
    return (p_->modules[mi].monCSupported & bit) == 0 || (m.incD & bit) == 0;
  };
  if ((code & 0xC000) != 0) return bDone(0x04);   // U/B/C: CCM ran
  uint16_t n = code & 0x3FFF;
  if (n == 0x0299 || n == 0x0234) return bDone(0x04) && dDone(0x01);
  if (n == 0x0171 || n == 0x0172 || n == 0x0174 || n == 0x0175)
    return bDone(0x02) && dDone(0x01);
  if (n >= 0x0300 && n <= 0x0312) return bDone(0x01);
  if (n == 0x0420 || n == 0x0430) return dDone(0x01);
  if ((n >= 0x0440 && n <= 0x0457) || n == 0x0496 || n == 0x0497) return dDone(0x04);
  if (n >= 0x0400 && n <= 0x0409) return dDone(0x80);
  if (n >= 0x0130 && n <= 0x0167) return dDone(0x20);
  if ((n >= 0x0030 && n <= 0x0038) || (n >= 0x0050 && n <= 0x0058)) return dDone(0x40);
  return bDone(0x04);
}

// A passing drive cycle: permanent codes whose fault is gone AND
// whose own monitor completed are erased. Confirmed codes and the
// MIL are NOT self-cleared here: MIL off goes with a scan-tool
// clear (Greg, Dec 20, 2026). A repaired fault left uncleared keeps
// its confirmed code and light; Ford's roughly 80-drive-cycle
// self-clear is not worth modeling in a scan-tool trainer.
void Simulator::permanentCheck() {
  for (uint8_t i = 0; i < p_->nModules; i++) {
    ModuleRt& m = mod_[i];
    for (int k = m.permanent.n - 1; k >= 0; k--) {
      uint16_t c = m.permanent.e[k].code;
      if (m.permanent.e[k].pc != PermClear::DriveCycle || ownerActive(i, c)) continue;
      if (!codeMonitorsComplete(i, c)) continue;
      m.permanent.remove(c);
    }
  }
}

float Simulator::driveCycleProgress() const {
  float len = settings.driveCycleSec ? (float)settings.driveCycleSec : 180.0f;
  return clampf(dcSec_ / len, 0, 1);
}
float Simulator::permCycleProgress() const {
  float len = settings.driveCycleSec ? (float)settings.driveCycleSec : 180.0f;
  return clampf(permSec_ / len, 0, 1);
}

// ============================================================ tick ========
void Simulator::tick(uint32_t nowMs) {
  if (!p_) return;
  if (!tickStarted_) { lastTickMs_ = nowMs; tickStarted_ = true; }
  float dt = (nowMs - lastTickMs_) / 1000.0f;
  lastTickMs_ = nowMs;
  if (dt <= 0) return;
  if (dt > 0.5f) dt = 0.5f;

  // Pedal springs back: no change for 3 s and not held -> back toward
  // rest in ~1 s. Rest is 0 on most cars; the Raptor drifts down to
  // 10% and stays there (Greg, Dec 19, 2026), so a student has to
  // deliberately turn APP all the way to zero to make it stall.
  if (!appHold_ && appKnob_ > p_->appRestPct && nowMs - appChangedMs_ > 3000) {
    appKnob_ -= 100.0f * dt;
    if (appKnob_ < p_->appRestPct) appKnob_ = p_->appRestPct;
  }

  if (s_.keyOn) { keyOnSec_ += dt; m_.keyOnSec += dt; }
  if (m_.crankLeft > 0) {
    m_.crankLeft -= dt;
    if (m_.crankLeft <= 0) {
      m_.crankLeft = 0;
      s_.running = true;
      onEngineStart();
    }
  }

  // Lean/underboost idle stall (Raptor, Dec 19, 2026): only at
  // 0 APP and 0 VSS does the engine die. Any throttle, or rolling
  // with VSS drawing rpm up, keeps it alive. About 2 s after start (or after returning
  // to a stall-prone idle) the impending stall shows as red/green
  // run LEDs flickering back and forth and rpm sagging; 2 s of that
  // and it stalls to red, rpm 0, key still on. Throttle above 10%
  // (or rolling, VSS > 0) cancels the warning and it keeps running,
  // trims still poor. Restarting is a normal start press.
  {
    bool stallCond = effectActive(Effect::LeanBanks) && s_.running &&
                     appKnob_ <= 0.0f && vssKnob_ <= 0.0f;
    if (stallCond) idleStallSec_ += dt; else idleStallSec_ = 0;
    stallWarn_ = stallCond && idleStallSec_ >= 2.0f;
    if (stallCond && idleStallSec_ >= 4.0f) stall();
  }

  // Mode 08 DPF service regen (Sierra, Greg Dec 22, 2026): runs
  // 60 s at 1500 rpm, soot falls 72.2% -> ~12%. Touching the pedal,
  // rolling, or shutting the engine off aborts it where it stands.
  if (regenLeft_ > 0) {
    if (!s_.running || appKnob_ > 0.0f || vssKnob_ > 0.0f || ectKnob_ < 70.0f) {
      regenLeft_ = 0;   // aborted, soot stays where it got to
    } else {
      regenLeft_ -= dt;
      sootPct_ -= (72.2f - 12.0f) * dt / 60.0f;
      if (sootPct_ < 12.0f) sootPct_ = 12.0f;
      if (regenLeft_ <= 0) { regenLeft_ = 0; regenDone_ = true; }
    }
  }

  ModelIn in{};
  in.keyOn = s_.keyOn;
  in.running = s_.running;
  in.cranking = m_.crankLeft > 0;
  in.app = appKnob_;
  in.vss = s_.running ? vssKnob_ : 0;
  in.ectEngine = ectKnob_;
  in.fuel = fuelKnob_;
  in.ambient = ambientKnob_;
  in.ectFault = effectActive(Effect::EctOpenHigh);
  in.mafIatFault = effectActive(Effect::MafIatUnplugged);
  in.purgeFault = effectActive(Effect::PurgeOpen);
  in.kamLost = effectActive(Effect::KamLost);
  in.leanFault = effectActive(Effect::LeanBanks);
  in.boostFault = effectActive(Effect::Underboost);
  in.ebpSkew = effectActive(Effect::EbpSkew);
  in.fuelPressHigh = effectActive(Effect::FuelPressHigh);
  in.stallWarn = stallWarn_;
  in.regenActive = regenLeft_ > 0;
  in.sootPct = sootPct_;
  in.keyOnSec = keyOnSec_;
  in.runSec = startSec_;
  stepModel(s_, m_, *p_, in, dt);

  // Bookkeeping
  if (s_.running) {
    startSec_ += dt;
    s_.timeSinceStartS = (uint32_t)startSec_;
    runAccum_ += dt;
    while (runAccum_ >= 1.0f) {
      runAccum_ -= 1.0f;
      s_.engineRunS++;
      if (s_.vssKph < 1 && appKnob_ < 1) s_.idleRunS++;
    }
    s_.minClear += dt / 60.0f;
    if (anyMil()) s_.minMil += dt / 60.0f;
    float km = s_.vssKph * dt / 3600.0f;
    s_.distClearKm += km;
    if (anyMil()) s_.distMilKm += km;
    // Warm-up (J1979): ECT rises >= 22 C (40 F) since start and reaches >= 70 C (160 F).
    if (!warmCounted_ && s_.ectC - ectAtStart_ >= 22.0f && s_.ectC >= 70.0f) {
      warmCounted_ = true;
      if (s_.warmups < 255) s_.warmups++;
    }
  }

  // Fault detection
  for (uint8_t f = 0; f < p_->nFaults; f++) {
    FaultRt& r = frt_[f];
    const FaultDef& fd = p_->faults[f];
    if (!r.active || !s_.keyOn) continue;
    switch (fd.trigger) {
      case Trigger::Continuous: {
        if (r.triggers >= 2) break;
        bool sameTrip = (r.lastTrip == startCount_);
        if (sameTrip && !settings.quickTrips) break;
        r.heldMs += (uint32_t)(dt * 1000);
        if (r.heldMs >= 5000) {   // the five-second rule
          r.heldMs = 0;
          r.lastTrip = startCount_;
          triggerFault(f);
        }
        break;
      }
      case Trigger::AfterStart:
        if (s_.running && !r.checkedThisCycle && startSec_ >= 5.0f) {
          r.checkedThisCycle = true;
          triggerFault(f);
        }
        break;
      case Trigger::AtKeyOn:
        if (!r.checkedThisCycle && keyOnSec_ >= 2.0f) {
          r.checkedThisCycle = true;
          triggerFault(f);
        }
        break;
      case Trigger::CommLoss:
        break;
    }
  }
  // Comm loss: a module that stops hearing the ECM for 5 s logs U0100.
  if (effectActive(Effect::EcmOffline) && s_.keyOn) {
    commLossSec_ += dt;
    if (commLossSec_ >= 5.0f) {
      for (uint8_t f = 0; f < p_->nFaults; f++)
        if (frt_[f].active && p_->faults[f].trigger == Trigger::CommLoss && frt_[f].triggers == 0) triggerFault(f);
    }
  }

  updateMonitors(dt);

  // Glitch demo: record every 100 ms; random mode distorts the served copy.
  if (nowMs - lastFrameMs_ >= kGlitchFrameMs) {
    lastFrameMs_ = nowMs;
    if (gmode_ != GlitchMode::Script) {
      served_ = s_;
      if (gmode_ == GlitchMode::Random) applyRandomGlitch(nowMs);
      recordFrame(served_);
    }
  }
  if (gmode_ == GlitchMode::Script) {
    if (playing_ && gcount_ && nowMs - scriptMs_ >= kGlitchFrameMs) {
      scriptMs_ = nowMs;
      gidx_ = (gidx_ + 1) % gcount_;
    }
    const LiveState* g = glitchFrame(gidx_);
    if (g) {
      bool k = s_.keyOn;
      served_ = *g;
      served_.keyOn = k;
    }
  } else if (gmode_ == GlitchMode::Off) {
    served_ = s_;
  }
}

// ============================================================ glitch ======
// Random mode distorts only what the bus serves, for 0.6-1.5 s at a time,
// and DTC logic never looks at served_ - so a glitch can never set a code,
// exactly like a real intermittent shorter than the five-second rule.
void Simulator::applyRandomGlitch(uint32_t nowMs) {
  if (nowMs >= glitchUntilMs_) {
    glitchType_ = 0;
    if (nextGlitchMs_ == 0) nextGlitchMs_ = nowMs + 2000;
    if (nowMs >= nextGlitchMs_) {
      glitchType_ = 1 + rand32() % 3;
      glitchUntilMs_ = nowMs + 600 + rand32() % 900;
      float mean = 60000.0f / (settings.glitchRatePerMin > 0.1f ? settings.glitchRatePerMin : 0.1f);
      nextGlitchMs_ = glitchUntilMs_ + (uint32_t)(mean * (0.5f + (rand32() % 1000) / 1000.0f));
    }
  }
  if (!served_.running) return;
  switch (glitchType_) {
    case 1: served_.rpm = (rand32() & 1) ? 0 : served_.rpm * 1.8f; break;   // CKP dropout / noise
    case 2: served_.vssKph = 0; break;                                      // VSS dropout
    case 3: served_.ectC = -40; break;                                      // ECT open spike
    default: break;
  }
}

void Simulator::recordFrame(const LiveState& s) {
  if (!frames_ || !gcap_) return;
  frames_[ghead_] = s;
  ghead_ = (ghead_ + 1) % gcap_;
  if (gcount_ < gcap_) gcount_++;
}

const LiveState* Simulator::glitchFrame(uint16_t i) const {
  if (!frames_ || i >= gcount_) return nullptr;
  uint16_t oldest = (gcount_ < gcap_) ? 0 : ghead_;
  return &frames_[(oldest + i) % gcap_];
}

// Script mode: a 30 s demo recording. ECT drops to -40 for 0.8 s at 12 s and
// RPM drops to 0 for 0.6 s at 20 s - each held >= 0.5 s so a tool polling a
// PID 2-5 times a second still catches it, all far under the 5 s rule. A VSS
// spike at 26 s. Step frame by frame (50 ms) from the web page.
void Simulator::buildScript() {
  if (!frames_) return;
  LiveState base = s_;
  ModelCtx mc = m_;
  ModelIn in{};
  in.keyOn = true; in.running = true;
  in.ectEngine = s_.ectC > -39 ? s_.ectC : ectKnob_;
  in.fuel = fuelKnob_; in.ambient = ambientKnob_; in.keyOnSec = 60; in.runSec = 60;
  gcount_ = 0; ghead_ = 0;
  for (uint16_t i = 0; i < gcap_; i++) {
    float t = i * (kGlitchFrameMs / 1000.0f);
    in.app = (t > 4 && t < 9) ? 35.0f : 0.0f;
    in.vss = 0;
    stepModel(base, mc, *p_, in, kGlitchFrameMs / 1000.0f);
    LiveState f = base;
    if (t >= 12.0f && t < 12.8f) f.ectC = -40;
    if (t >= 20.0f && t < 20.6f) f.rpm = 0;
    if (t >= 26.0f && t < 26.6f) f.vssKph = 140;
    recordFrame(f);
  }
  gidx_ = 0;
}

void Simulator::setGlitchMode(GlitchMode g, uint32_t nowMs) {
  gmode_ = g;
  playing_ = true;
  nextGlitchMs_ = nowMs + 2000;
  glitchUntilMs_ = 0;
  if (g == GlitchMode::Script) buildScript();
  else { gcount_ = 0; ghead_ = 0; gidx_ = 0; }
}

void Simulator::glitchStep(int d) {
  if (!gcount_) return;
  playing_ = false;
  int i = (int)gidx_ + d;
  while (i < 0) i += gcount_;
  gidx_ = (uint16_t)(i % gcount_);
}

void Simulator::glitchSeek(uint16_t idx) {
  if (gcount_) { gidx_ = idx % gcount_; playing_ = false; }
}

// ============================================================ CAN I/O =====
bool Simulator::sendFrame(uint32_t id, const uint8_t* d, uint8_t n) {
  CanFrame f;
  f.id = id;
  f.dlc = 8;
  memset(f.data, p_ ? p_->padByte : 0x55, 8);   // ISO 15765-4: always DLC 8, pad the rest
  memcpy(f.data, d, n);
  bool ok = tx_ ? tx_(f, txCtx_) : false;
  if (ok) txCount_++;
  if (log_) log_(f, true, logCtx_);
  return ok;
}

// ISO 15765-2 transmit. Single frame if <= 7 bytes: [0L data...]. Else
// first frame [1L LL d0..d5], then wait (N_Bs, 1000 ms max) for the tester's
// flow control on our physical request ID: [30 BS STmin] continue,
// [31] wait, [32] overflow/abort. Then consecutive frames [2n d...] with n
// counting 1..F,0..., at least STmin apart, BS frames per block (0 = all).
//
// The first frame is delayed, staggered by module: 10 ms for the first
// module, 20 ms for the second, 30 ms for the third, 40 ms for the
// fourth, all inside the 50 ms P2 maximum. Added Dec 14, 2026, after
// an Autel tool ACKed immediate (<1 ms, back-to-back) responses at the
// CAN layer, retried the same request three times, and moved on to
// 29-bit and 250 kbps protocol variants without ever locking onto
// 11-bit 500 kbps. A real ECU takes several milliseconds to answer and
// modules naturally stagger; this mimics that instead of racing the
// tester's ISO-TP layer. poll() sends the held frame when it is due.
void Simulator::sendResponse(uint8_t mi, const uint8_t* data, uint16_t len, uint64_t nowUs) {
  TxSess& t = sess_[mi];
  if (len > kMaxResp) len = kMaxResp;
  memcpy(t.buf, data, len);
  t.len = len;
  t.pos = 0;
  t.sn = 1;
  t.bs = 0;
  t.bsCnt = 0;
  t.waits = 0;
  t.stminUs = 0;
  t.active = true;
  t.waitFc = false;
  t.pendingFirst = true;
  t.nextUs = nowUs + (uint64_t)(10 + mi * 10) * 1000ULL;
}

void Simulator::poll(uint64_t nowUs) {
  if (!p_) return;
  for (uint8_t i = 0; i < p_->nModules; i++) {
    TxSess& t = sess_[i];
    if (!t.active) continue;
    if (t.waitFc) {
      if (nowUs > t.fcDeadlineUs) t.active = false;   // N_Bs timeout: abandon, like a real ECU
      continue;
    }
    if (nowUs < t.nextUs) continue;
    if (t.pendingFirst) {
      // P2 delay elapsed: send the single frame, or the first frame
      // of a multi-frame response and then wait for flow control.
      bool ok;
      if (t.len <= 7) {
        uint8_t b[8];
        b[0] = (uint8_t)t.len;
        memcpy(b + 1, t.buf, t.len);
        ok = sendFrame(p_->modules[i].respId, b, (uint8_t)(t.len + 1));
        if (ok) { t.active = false; t.pendingFirst = false; }
      } else {
        uint8_t b[8];
        b[0] = 0x10 | ((t.len >> 8) & 0x0F);
        b[1] = t.len & 0xFF;
        memcpy(b + 2, t.buf, 6);
        ok = sendFrame(p_->modules[i].respId, b, 8);
        if (ok) {
          t.pos = 6;
          t.sn = 1;
          t.pendingFirst = false;
          t.waitFc = true;
          t.waits = 0;
          t.fcDeadlineUs = nowUs + 1000000ULL;   // N_Bs
        }
      }
      if (!ok) t.nextUs = nowUs + 500;   // TX queue full / bus off: retry shortly
      continue;
    }
    uint8_t b[8];
    b[0] = 0x20 | (t.sn & 0x0F);
    uint16_t n = t.len - t.pos;
    if (n > 7) n = 7;
    memcpy(b + 1, t.buf + t.pos, n);
    if (!sendFrame(p_->modules[i].respId, b, (uint8_t)(n + 1))) { t.nextUs = nowUs + 500; continue; }
    t.pos += n;
    t.sn = (t.sn + 1) & 0x0F;
    if (t.pos >= t.len) { t.active = false; continue; }
    if (t.bs && ++t.bsCnt >= t.bs) {
      t.waitFc = true;
      t.fcDeadlineUs = nowUs + 1000000ULL;
    }
    t.nextUs = nowUs + (t.stminUs ? t.stminUs : 200);   // 200 us floor keeps the TX queue from flooding
  }
}

void Simulator::onFrame(const CanFrame& f, uint64_t nowUs) {
  if (!p_) return;
  rxCount_++;
  if (log_) log_(f, false, logCtx_);
  const uint8_t pci = f.data[0] >> 4;
  const bool functional = (f.id == kFunctionalId);
  for (uint8_t i = 0; i < p_->nModules; i++) {
    const ModuleDef& m = p_->modules[i];
    if (!functional && f.id != m.reqId) continue;
    if (!moduleOnline(i)) continue;
    if (pci == 3 && !functional) {   // flow control for our multi-frame response
      TxSess& t = sess_[i];
      if (!t.active || !t.waitFc) continue;
      uint8_t fs = f.data[0] & 0x0F;
      if (fs == 0) {
        t.bs = f.data[1];
        t.bsCnt = 0;
        uint8_t st = f.data[2];
        if (st <= 0x7F) t.stminUs = st * 1000u;
        else if (st >= 0xF1 && st <= 0xF9) t.stminUs = (st - 0xF0) * 100u;
        else t.stminUs = 127000u;   // reserved values: use the max (ISO 15765-2)
        t.waitFc = false;
        t.nextUs = nowUs + t.stminUs;
      } else if (fs == 1) {
        if (++t.waits > 10) t.active = false;   // N_WFTmax
        else t.fcDeadlineUs = nowUs + 1000000ULL;
      } else {
        t.active = false;   // overflow
      }
      continue;
    }
    if (pci != 0) continue;   // OBD requests are always single frames
    uint8_t len = f.data[0] & 0x0F;
    if (len == 0 || len > 7) continue;
    static uint8_t out[kMaxResp];
    uint16_t n = handleRequest(i, f.data + 1, len, functional, out);
    if (n) {
      sess_[i].active = false;   // a new request cancels an unfinished response
      sendResponse(i, out, n, nowUs);
    }
  }
}

// ============================================================ services ====
bool Simulator::pidSupported(uint8_t mi, uint8_t pid) const {
  const ModuleDef& m = p_->modules[mi];
  for (uint8_t k = 0; k < m.nPids; k++)
    if (m.pids[k] == pid) return true;
  if ((pid & 0x1F) == 0) {   // bitmap PID: supported if anything above it is
    if (pid == 0) return true;
    for (uint8_t k = 0; k < m.nPids; k++)
      if (m.pids[k] > pid) return true;
  }
  return false;
}

// Freeze-frame PIDs: the module's live PIDs minus status/static/big ones
// that make no sense as a snapshot, plus PID 02.
bool Simulator::ffPidSupported(uint8_t mi, uint8_t pid) const {
  static const uint8_t excl[] = {0x01, 0x13, 0x1C, 0x1D, 0x1E, 0x41, 0x4F, 0x51, 0x63, 0x65, 0x7F, 0x81,
                                 0x82, 0x85, 0x89, 0x8A, 0x8B};
  if (pid == 0x02) return true;
  for (uint8_t e : excl)
    if (pid == e) return false;
  if ((pid & 0x1F) == 0) {
    if (pid == 0) return true;
    const ModuleDef& m = p_->modules[mi];
    for (uint8_t k = 0; k < m.nPids; k++)
      if (m.pids[k] > pid && ffPidSupported(mi, m.pids[k])) return true;
    return false;
  }
  return pidSupported(mi, pid);
}

void Simulator::buildBitmap(uint8_t mi, uint8_t base, bool ff, uint8_t out[4]) const {
  memset(out, 0, 4);
  for (int k = 1; k <= 32; k++) {
    int pid = base + k;
    if (pid > 0xFF) break;
    bool sup = ff ? ffPidSupported(mi, (uint8_t)pid) : pidSupported(mi, (uint8_t)pid);
    if (sup) out[(k - 1) / 8] |= 0x80 >> ((k - 1) % 8);
  }
}

// Mode 03/07/0A on CAN: [43 count DTC DTC ...]. Every module answers, even
// with zero codes (count 00) - that's how the tool learns who is out there.
uint16_t Simulator::buildDtcReply(uint8_t sid, const CodeList& l, uint8_t* o) const {
  o[0] = sid + 0x40;
  o[1] = l.n;
  for (uint8_t k = 0; k < l.n; k++) {
    o[2 + 2 * k] = l.e[k].code >> 8;
    o[3 + 2 * k] = l.e[k].code & 0xFF;
  }
  return 2 + 2 * l.n;
}

bool Simulator::requestRegen() {
  if (!p_ || !p_->diesel || regenLeft_ > 0) return regenLeft_ > 0;
  // Enable criteria (Greg, Dec 22, 2026): engine running at operating
  // temperature, vehicle stopped, pedal released, and no P0471 pending
  // or current - a skewed exhaust-pressure sensor cannot be trusted
  // to judge the filter.
  bool p0471 = mod_[0].pending.has(P(0x0471)) || mod_[0].confirmed.has(P(0x0471));
  // regenDone_: soot already low, switch requests, ECM decides (fleet
  // inhibit when no regen is needed).
  if (!s_.running || ectKnob_ < 70.0f || vssKnob_ > 0.0f ||
      appKnob_ > 0.0f || p0471 || regenDone_) return false;
  regenLeft_ = 60.0f;
  regenDone_ = false;
  return true;
}

uint16_t Simulator::handleRequest(uint8_t mi, const uint8_t* rq, uint8_t len, bool functional, uint8_t* o) {
  const ModuleDef& m = p_->modules[mi];
  ModuleRt& mr = mod_[mi];
  const uint8_t sid = rq[0];
  PidCtx ctx{p_, &m, &served_, {0, 0, 0, 0}, 0};
  pid01Bytes(mi, ctx.pid01);

  switch (sid) {
    case 0x01: {   // current data: up to 6 PIDs per request, answer the ones we have
      if (len < 2) return 0;
      uint16_t n = 0;
      o[n++] = 0x41;
      for (uint8_t k = 1; k < len && k <= 6; k++) {
        uint8_t pid = rq[k];
        if (!pidSupported(mi, pid)) continue;
        uint8_t tmp[48];
        int dl;
        if ((pid & 0x1F) == 0) { buildBitmap(mi, pid, false, tmp); dl = 4; }
        else dl = encodePid(pid, ctx, tmp);
        if (dl < 0 || n + 1 + dl > kMaxResp) continue;
        o[n++] = pid;
        memcpy(o + n, tmp, dl);
        n += dl;
      }
      return n > 1 ? n : 0;   // nothing supported: stay silent (J1979 on CAN)
    }
    case 0x02: {   // freeze frame: pairs of [PID frame#]
      if (len < 3) return 0;
      uint16_t n = 0;
      o[n++] = 0x42;
      for (uint8_t k = 1; k + 1 < len; k += 2) {
        uint8_t pid = rq[k], frame = rq[k + 1];
        if (frame != 0 || !ffPidSupported(mi, pid)) continue;
        uint8_t tmp[48];
        int dl;
        if ((pid & 0x1F) == 0) { buildBitmap(mi, pid, true, tmp); dl = 4; }
        else if (!mr.ffValid && pid != 0x02) continue;
        else {
          PidCtx fc{p_, &m, &mr.ff, {0}, mr.ffValid ? mr.ffDtc : (uint16_t)0};
          memcpy(fc.pid01, ctx.pid01, 4);
          dl = encodePid(pid, fc, tmp);
        }
        if (dl < 0) continue;
        o[n++] = pid;
        o[n++] = frame;
        memcpy(o + n, tmp, dl);
        n += dl;
      }
      return n > 1 ? n : 0;
    }
    case 0x03: return buildDtcReply(0x03, mr.confirmed, o);
    case 0x07: return buildDtcReply(0x07, mr.pending, o);
    case 0x0A: return buildDtcReply(0x0A, mr.permanent, o);
    case 0x04:
      clearCodes(functional ? -1 : mi);
      o[0] = 0x44;
      return 1;
    case 0x06: {   // on-board monitor test results
      if (len < 2 || m.nM06 == 0) return 0;
      uint8_t mid = rq[1];
      if ((mid & 0x1F) == 0) {   // supported-MID bitmap
        o[0] = 0x46; o[1] = mid; memset(o + 2, 0, 4);
        bool any = false;
        for (uint8_t k = 0; k < m.nM06; k++) {
          int d = m.m06[k].mid - mid;
          if (d >= 1 && d <= 32) { o[2 + (d - 1) / 8] |= 0x80 >> ((d - 1) % 8); any = true; }
          if (m.m06[k].mid > mid + 32) { o[5] |= 0x01; any = true; }
        }
        return (any || mid == 0) ? 6 : 0;
      }
      // Each test record repeats the MID: [MID TID UASID TVh TVl MINh MINl MAXh MAXl]
      uint16_t n = 0;
      o[n++] = 0x46;
      for (uint8_t k = 0; k < m.nM06; k++) {
        const Mode06Test& t = m.m06[k];
        if (t.mid != mid) continue;
        uint16_t tv = (t.failEffect != Effect::None && effectActive(t.failEffect)) ? t.failValue
                      : (regenDone_ && t.regenValue != 0xFFFF) ? t.regenValue : t.value;
        uint8_t r[9] = {t.mid, t.tid, t.uasid, (uint8_t)(tv >> 8), (uint8_t)tv,
                        (uint8_t)(t.min >> 8), (uint8_t)t.min, (uint8_t)(t.max >> 8), (uint8_t)t.max};
        memcpy(o + n, r, 9);
        n += 9;
      }
      return n > 1 ? n : 0;
    }
    case 0x08: {   // request control of on-board system
      // Only the Sierra ECM offers a test: TID $02, particulate
      // filter regeneration (standardized Mode 08 test ID).
      if (len < 2 || mi != 0 || !p_->diesel) {
        if (functional) return 0;
        o[0] = 0x7F; o[1] = 0x08; o[2] = 0x11;   // serviceNotSupported
        return 3;
      }
      uint8_t tid = rq[1];
      if (tid == 0x00) {   // supported-test bitmap: TID $02 only
        o[0] = 0x48; o[1] = 0x00; o[2] = 0x40; o[3] = o[4] = o[5] = 0;
        return 6;
      }
      if (tid != 0x02) {
        o[0] = 0x7F; o[1] = 0x08; o[2] = 0x12;   // subFunctionNotSupported
        return 3;
      }
      if (regenLeft_ > 0) {   // already proceeding
        o[0] = 0x48; o[1] = 0x02; o[2] = 0x01;   // in progress
        return 3;
      }
      if (regenDone_ && sootPct_ <= 12.5f) {   // test complete
        o[0] = 0x48; o[1] = 0x02; o[2] = 0x00;   // complete
        return 3;
      }
      if (!requestRegen()) {
        o[0] = 0x7F; o[1] = 0x08; o[2] = 0x22;   // conditionsNotCorrect
        return 3;
      }
      o[0] = 0x48; o[1] = 0x02; o[2] = 0x01;   // test proceeding
      return 3;
    }
    case 0x09: {   // vehicle information
      if (len < 2) return 0;
      uint8_t pid = rq[1];
      switch (pid) {
        case 0x00: {
          o[0] = 0x49; o[1] = 0x00; memset(o + 2, 0, 4);
          if (m.reportsVin) o[2] |= 0x40;   // PID 02
          o[2] |= 0x10;                       // PID 04 CALID
          o[2] |= 0x04;                       // PID 06 CVN
          o[3] |= 0x40;                       // PID 0A ECU name
          return 6;
        }
        case 0x02:   // [49 02 01 + 17 ASCII] = 20 bytes -> FF + 2 CFs
          if (!m.reportsVin || !p_->vin) return 0;
          o[0] = 0x49; o[1] = 0x02; o[2] = 0x01;
          memcpy(o + 3, p_->vin, 17);
          return 20;
        case 0x04: {   // [49 04 count + 16 bytes per CALID, NUL padded]
          o[0] = 0x49; o[1] = 0x04; o[2] = 0x01;
          memset(o + 3, 0, 16);
          size_t l = strlen(m.calid);
          memcpy(o + 3, m.calid, l > 16 ? 16 : l);
          return 19;
        }
        case 0x06:   // [49 06 count + 4 bytes per CVN]
          o[0] = 0x49; o[1] = 0x06; o[2] = 0x01;
          o[3] = m.cvn >> 24; o[4] = m.cvn >> 16; o[5] = m.cvn >> 8; o[6] = m.cvn;
          return 7;
        case 0x0A: {   // [49 0A 01 + 20 bytes: acronym(4) '-' name(15)]
          o[0] = 0x49; o[1] = 0x0A; o[2] = 0x01;
          memset(o + 3, 0, 20);
          size_t a = strlen(m.acronym), b = strlen(m.name);
          memcpy(o + 3, m.acronym, a > 4 ? 4 : a);
          o[7] = '-';
          memcpy(o + 8, m.name, b > 15 ? 15 : b);
          return 23;
        }
        default: return 0;
      }
    }
    default:
      if (functional) return 0;   // never NRC a broadcast
      o[0] = 0x7F; o[1] = sid; o[2] = 0x11;   // serviceNotSupported
      return 3;
  }
}

}  // namespace obdsim
