// obdsim.h - core types for the ECU simulator.
//
// This library is plain C++17 with no Arduino or ESP-IDF includes, so the
// whole OBD side (profiles, live-data model, DTC tiers, readiness, ISO-TP,
// every service) compiles and runs on a PC under test/host. The firmware in
// src/ only adds the TWAI driver, the LCD, the encoders and the web page.
//
// Comment convention used everywhere in the profiles:
//   MEASURED  - read off the real car with the Autel MS906 Pro (capture date
//               given in the profile header). Do not "tidy" these numbers.
//   INFERRED  - chosen to be plausible, or derived from a measured value by a
//               stated rule. Replace with a capture when you have one.
//   PLACEHOLDER - no data at all yet (CALID, CVN). Obvious on purpose.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace obdsim {

// ---------------------------------------------------------------- CAN -----
struct CanFrame {
  uint32_t id = 0;     // 11-bit identifier
  uint8_t dlc = 8;     // ISO 15765-4 says OBD frames are always DLC 8 (padded)
  uint8_t data[8] = {0};
};

// Functional (broadcast) request ID. Every OBD ECU listens here.
constexpr uint32_t kFunctionalId = 0x7DF;

// ---------------------------------------------------------------- DTC -----
// Two bytes per code. The top two bits of the first byte are the system
// letter: 00 P, 01 C, 10 B, 11 U. The remaining 14 bits are the four digits,
// so P0751 is 07 51, P1339 is 13 39 and U0100 is C1 00.
constexpr uint16_t P(uint16_t hex4) { return hex4 & 0x3FFF; }
constexpr uint16_t C(uint16_t hex4) { return 0x4000 | (hex4 & 0x3FFF); }
constexpr uint16_t B(uint16_t hex4) { return 0x8000 | (hex4 & 0x3FFF); }
constexpr uint16_t U(uint16_t hex4) { return 0xC000 | (hex4 & 0x3FFF); }
void dtcToString(uint16_t code, char out[6]);   // "P0118"
bool dtcFromString(const char* s, uint16_t* out);

// PID 51 fuel type codes (SAE J1979 table A7)
enum class FuelType : uint8_t { Gasoline = 0x01, Diesel = 0x04 };

// --------------------------------------------------------- live state -----
// Engineering units only. PID encoding (raw bytes) happens in pid_codec.cpp,
// in one place, so a scaling error can only live in one place.
// One LiveState is the whole "frame" of the car at an instant: the freeze
// frame is a copy of it and the glitch playback buffer stores them, which is
// what keeps every linked PID in a snapshot consistent with the others.
struct LiveState {
  // operator side
  bool keyOn = false, running = false;
  float appPct = 0;          // operator pedal 0..100 (not a PID by itself)
  float vssKph = 0;
  float ectC = 20;           // what the ECT sensor reports after faults
  float fuelLevelPct = 50;
  float ambientC = 20;

  // engine, gas and diesel shared
  float rpm = 0, loadPct = 0, absLoadPct = 0, mafGs = 0, mapKpa = 100, baroKpa = 100;
  float iatC = 20, iat2C = 20, timingDeg = 0;
  bool timingRawMax = false;  // Versa KOEO: PID 0E raw FF (MEASURED)
  float tpAbsPct = 0, tpRelPct = 0, tpBPct = 0, tacCmdPct = 0, appDPct = 0, appEPct = 0;
  uint8_t fuelSys1 = 0, fuelSys2 = 0;   // PID 03 codes
  float stft[2] = {0, 0}, ltft[2] = {0, 0};
  float o2v[4] = {0.45f, 0.45f, 0.45f, 0.45f};      // B1S1 B1S2 B2S1 B2S2 volts
  float o2trim[4] = {0, 0, 0, 0};                   // PID 14-19 byte B, %
  bool o2trimUsed[4] = {false, false, false, false};
  float lambdaWb = 1.0f, wbVolt = 2.24f, eqCmd = 1.0f;
  float purgePct = 0, evapPa = 0, catC[2] = {20, 20}, moduleV = 12.6f;
  float fuelPressKpa = 0, railKpa = 0, ethanolPct = 0;

  // diesel
  float oilC = 20, injTimingDeg = 0, fuelRateLph = 0, torqueDemandPct = 0, torqueActualPct = 0;
  float railCmdKpa = 0, railActKpa = 0, railTempC = 20, railBKpa = 0;
  float boostCmdKpa = 100, boostActKpa = 100, vgtCmdPct = 0, vgtActPct = 0;
  float ebpKpa = 100;   // exhaust back pressure, PID 73 (Sierra)
  float egrCmdPct = 0, egrActPct = 0, egrTempC[2] = {20, 20};
  float iatSensC[3] = {20, 20, 20}, cacC[2] = {20, 20}, egtC[4] = {20, 20, 20, 20};
  float dpfDeltaKpa = 0, noxPpm[2] = {0, 0}, reagentPct = 0, reagentRateLph = 0;
  float iafCmdPct = 0, iafPosPct = 0, regenTriggerPct = 0;
  bool regenActive = false;      // Mode 08 service regen running (Sierra)
  float regenSecLeft = 0;
  float sootPct = 72.2f;         // DPF soot load, falls during regen
  bool glowLamp = false;

  // bookkeeping (ECM-level, shared by every module of the car)
  uint32_t timeSinceStartS = 0;           // PID 1F
  float distMilKm = 0, distClearKm = 0;   // PID 21, 31
  uint8_t warmups = 0;                    // PID 30
  float minClear = 0, minMil = 0;         // PID 4E, 4D (minutes, engine running)
  uint32_t engineRunS = 0, idleRunS = 0;  // PID 7F totals
};

// --------------------------------------------------------- profiles -------
enum class Effect : uint8_t {
  None,
  EctOpenHigh,     // ECT circuit high (open): ECT reads -40 C
  MafIatUnplugged, // MAF/IAT connector off: MAF 0 g/s, IAT -40 C
  PurgeOpen,       // EVAP purge solenoid circuit open: purge reads 0 %
  GlowPlug,        // one glow plug open: no live-data change (lamp still works)
  EcmOffline,      // ECM stops answering on the bus
  ShiftSolA,       // TCM shift solenoid A: no live change in generic OBD
  KamLost,         // keep-alive memory lost: LTFT reads 0
  LeanBanks,       // lean both banks (vacuum leak): trims driven up at low APP, stalls at idle
  Underboost,      // P0299: actual boost capped near baro while command climbs
  CamSensorFault,  // P0340: CCM incomplete, long crank (5 s)
  EbpSkew,         // P0471: EBP reads +15 kPa, fails KOEO correlation
  FuelPressHigh,   // P018D: low-side fuel pressure sensor circuit high, reads at limit
};

struct Mode06Test {
  uint8_t mid, tid, uasid;
  uint16_t value, min, max;
  // Optional dynamic result: while failEffect is active the test
  // reports failValue (outside its limits) instead of value. This is
  // how a fault toggle shows up in Mode 06 as a failed monitor.
  uint16_t failValue = 0;
  Effect failEffect = Effect::None;
  // Optional post-regen result: after a completed Mode 08 service
  // regen the test reports regenValue instead of value (Sierra DPF
  // story, Greg Dec 22, 2026). 0xFFFF = no regen variant.
  uint16_t regenValue = 0xFFFF;
};

// Big diesel PIDs carry fixed per-truck data (AECD timers). Stored as the
// exact raw payload so a capture can be pasted in byte for byte.
struct RawPid {
  uint8_t pid;
  const uint8_t* data;
  uint8_t len;
};

struct ModuleDef {
  const char* acronym;   // <= 4 chars, Mode 09 PID 0A
  const char* name;      // <= 15 chars, Mode 09 PID 0A
  uint16_t reqId;        // physical request ID (response ID - 8)
  uint16_t respId;
  const uint8_t* pids;   // Mode 01 data PIDs (bitmap PIDs 00/20/40... are generated)
  uint8_t nPids;
  const RawPid* raw;     // fixed raw payloads for PIDs listed above
  uint8_t nRaw;
  // PID 01 bytes B-D. Supported bits are the real car's (see each profile).
  uint8_t monBSupported;   // bits 0..2: misfire, fuel, CCM
  uint8_t monCSupported;   // byte C, spark or compression meaning per PID 01 byte B bit 3
  uint8_t stockIncB;       // bits 0..2 as captured (1 = incomplete), shifted into 4..6 at encode
  uint8_t stockIncD;
  uint8_t clearIncB;       // what Mode 04 leaves incomplete in byte B
  bool reportsVin;
  const char* calid;       // 16 chars max, PLACEHOLDER until captured
  uint32_t cvn;            // PLACEHOLDER until captured
  int16_t rpmOffset;       // TCM sees RPM a few counts off the ECM (MEASURED on Versa)
  float ectOffsetC;
  float voltRun, voltKoeo;
  int16_t tssOffsetS;      // time since start offset
  uint8_t pid1C;           // OBD standard this module claims (Versa ECM and TCM differ, MEASURED)
  const Mode06Test* m06;
  uint8_t nM06;
};

enum class Trigger : uint8_t {
  Continuous,   // 5 continuous seconds with the key on (the five-second rule)
  AfterStart,   // checked once, 5 s after each start (Versa P0444 MEASURED behavior)
  AtKeyOn,      // checked once, 2 s after each key-on (Sierra P1339 glow plug)
  CommLoss,     // set by a module that stops hearing the ECM
};


enum class PermClear : uint8_t { DriveCycle, KeyCycle };

struct FaultDef {
  const char* id;          // short key for the web API, e.g. "P0118"
  const char* label;       // what the instructor sees
  uint8_t module;          // index in Profile::modules that stores the codes
  uint16_t dtcs[3];
  uint8_t nDtc;
  Trigger trigger;
  Effect effect;
  bool requestsMil;        // emissions code that commands the MIL when confirmed
  int8_t milProxyModule;   // -1 none; else module that stores milProxyDtc (P0700 in ECM)
  uint16_t milProxyDtc;
  uint8_t blocksMonC;      // byte C monitors that cannot complete while active
  bool blocksFuelMon;
  PermClear permClear;
  bool measured;           // code seen on the real car
  bool blocksCcm = false;  // CCM (PID 01 byte B bit 2) stays incomplete while active
};

struct StockDtc {
  uint8_t module;
  uint16_t code;
  bool pending, confirmed, permanent;
  PermClear permClear;
};

struct Calibration {
  // warm-idle values for the gas model (diesel uses its own block below)
  float idleRpm, maxNoLoadRpm, coldIdleAddRpm;
  float idleLoad, idleAbsLoad, idleMaf, idleMap, baro, idleTiming;
  float idleTpAbs, idleTpRel, tpBOffset, idleTac;
  float appDRest, appDMax, appERest, appEMax;
  float stft[2], ltft[2], eqCmd, eqCold;
  float o2Rear[2];               // B1S2, B2S2 steady volts (healthy cat)
  float catSwitchRatio;          // rear/front switch ratio: ~0 healthy, 0.7 near P0420
  bool o2TrimFront;              // PID 14/18 byte B used (Impala MEASURED)
  float frontTrimPct[2];
  float koeoMaf, koeoTpAbs, koeoTpRel, koeoTac, koeoLambda, koeoO2[4];
  bool koeoTimingMax;
  float iatC, iat2Offset;
  bool catFixed; float catFixedC, catIdleC;
  float purgeWarmPct, evapWarmPa;
  float fuelPressKpa, railIdleKpa, ethanolPct;
  float closedLoopEctC;          // below this: open loop (PID 03 = 1)
  // stock operator settings at profile load
  float ectStock, ambientStock, fuelStock, appStock;
  bool stockRunning;
};

struct DieselCal {
  float oilOffsetC, iatSens[3], cac[2], egrTemp[2], egt[4];
  float fuelRateIdle, injTimingIdle, torqueDemandIdle, torqueActualIdle;
  float railActIdle, railCmdIdle, railTemp, railBIdle;
  float boostActIdle, boostCmdIdle, mapIdle, vgtActIdle, vgtCmdIdle, egrIdle;
  float dpfDeltaIdle, noxIdle[2], reagentPct, reagentRate, iafCmd, iafPos, regenTrigger;
  float liftPumpKpa, koeoRailKpa, koeoVgt, glowSecAt10C;
};

struct Bookkeeping {
  uint32_t timeSinceStartS;
  float distMilKm, distClearKm;
  uint8_t warmups;
  float minClear, minMil;
  uint32_t engineRunS, idleRunS;
};

struct Profile {
  const char* key;        // "versa"
  const char* label;      // web page
  const char* lcdName;    // <= 20 chars
  const char* vin;        // 17 chars, obfuscated, valid check digit; nullptr = empty slot
  bool enabled;           // empty slot 4 is false until you fill it in
  FuelType fuel;
  bool compression;       // diesel monitor set (PID 01 byte B bit 3)
  uint8_t pid13;          // O2 sensor locations
  uint8_t pid1C;          // OBD standard
  uint8_t pid4F[4];       // max-value PID (equiv ratio, O2 V, O2 mA, MAP/10)
  uint8_t padByte;        // ISO-TP padding
  const ModuleDef* modules;
  uint8_t nModules;
  const FaultDef* faults;
  uint8_t nFaults;
  const StockDtc* stockDtcs;
  uint8_t nStockDtcs;
  const char* const* stockFaultsOn;  // fault ids whose toggle is ON at load
  uint8_t nStockFaultsOn;
  Calibration cal;
  const DieselCal* diesel;           // nullptr for gas
  void (*stockFreezeFrame)(LiveState&);  // nullptr = none stored at load
  uint16_t stockFfDtc;
  uint8_t stockFfModule;
  Bookkeeping book;
  float evapFuelMin, evapFuelMax;    // EVAP monitor fuel-level window (0,0 = none)
  float appRestPct = 0;              // pedal springs back to this, not zero (Raptor: 10)
  bool vssDrivesRpm = true;          // false: rpm answers to APP only (Raptor)
  float crankSec = 0.9f;             // normal crank time before it catches
  bool p1000OnClear = false;         // Mode 04 sets P1000 + all monitors incomplete (Versa)
};

// Registry (profiles.cpp). Slot order is the LCD/web order.
constexpr uint8_t kMaxProfiles = 4;
const Profile* profileAt(uint8_t slot);   // nullptr only for an index past the end
uint8_t profileCount();

// VIN check digit per 49 CFR 565 (position 9). Returns '0'..'9' or 'X'.
char vinCheckDigit(const char* vin17);
bool vinValid(const char* vin17);

}  // namespace obdsim
