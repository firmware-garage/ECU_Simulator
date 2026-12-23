// profile_versa.cpp - 2012 Nissan Versa sedan, 1.6 L HR16DE, CVT.
//
// Source: Autel MS906 Pro generic OBD screens, November 12, 2026. Warm-ish
// idle (~160 s after start, ECT 50 C), KOEO, the P0444 freeze frame, codes in
// every tier, Mode 06 MID 01. Confirmed ISO 15765-4 CAN 500 kbps 11-bit.
// Responders: 0x7E8 ECM, 0x7E9 TCM (a TCM answering generic OBD = the CVT).
//
// VIN: firmware 3N1CN7AP3CL500456. WMI 3N1 (Nissan Mexico), VDS CN7AP
// (Versa sedan 1.6), year C = 2012, plant L. Serial replaced with 500456 and
// position 9 recalculated (= 3). The source VIN is not stored anywhere here.
#include "obdsim.h"

namespace obdsim {
namespace versa {

// Mode 01 PID lists (MEASURED, from the screens). Bitmaps 00/20/40 are
// generated from these, so the tool sees exactly this list.
static const uint8_t kEcmPids[] = {0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11,
                                   0x13, 0x15, 0x1C, 0x1F, 0x21, 0x24, 0x2E, 0x2F, 0x30, 0x31, 0x32, 0x33,
                                   0x34,0x3C, 0x42, 0x43, 0x44, 0x45, 0x47, 0x49, 0x4A, 0x4C, 0x4D, 0x4E, 0x51};
static const uint8_t kTcmPids[] = {0x01, 0x04, 0x05, 0x0C, 0x0D, 0x11, 0x1C, 0x1F, 0x21, 0x42, 0x45, 0x47};

// Mode 06 MID 01 (MEASURED TIDs, all zero: O2 monitor hadn't run since the
// clear). Voltage TIDs use UASID 0x0A, the blank ones 0x01 (raw) - INFERRED
// unit IDs until the tool's raw view confirms them.
static const Mode06Test kM06[] = {
    {0x01, 0x83, 0x0A, 0, 0, 0}, {0x01, 0x84, 0x0A, 0, 0, 0}, {0x01, 0x85, 0x0A, 0, 0, 0},
    {0x01, 0x86, 0x0A, 0, 0, 0}, {0x01, 0x88, 0x0A, 0, 0, 0}, {0x01, 0x89, 0x01, 0, 0, 0},
    {0x01, 0x8A, 0x01, 0, 0, 0}, {0x01, 0x8B, 0x0A, 0, 0, 0}, {0x01, 0x8D, 0x01, 0, 0, 0},
    {0x01, 0x8E, 0x01, 0, 0, 0}, {0x01, 0x8F, 0x01, 0, 0, 0}, {0x01, 0x90, 0x01, 0, 0, 0},
    // Misfire counts per cylinder (INFERRED teaching values, Greg Dec 20,
    // 2026): MID A2-A5 = cylinders 1-4, TID 0B = EWMA over last 10 drive
    // cycles, TID 0C = last/current cycle, UASID 0x24 = 1 count/bit.
    // Cylinder 3 is misfiring at 84 counts against a 100-count limit:
    // close enough to find in Mode 06, not enough to set P0303. The
    // other cylinders sit at zero or one count, as Greg usually sees
    // in practice (Dec 20, 2026). Real limits are often reported as 65535 (no count
    // threshold, the code sets on rate); a finite limit is used here so
    // students can see the margin.
    {0xA2, 0x0B, 0x24, 0, 0, 100}, {0xA2, 0x0C, 0x24, 1, 0, 100},
    {0xA3, 0x0B, 0x24, 0, 0, 100}, {0xA3, 0x0C, 0x24, 0, 0, 100},
    {0xA4, 0x0B, 0x24, 61, 0, 100}, {0xA4, 0x0C, 0x24, 84, 0, 100},
    {0xA5, 0x0B, 0x24, 1, 0, 100}, {0xA5, 0x0C, 0x24, 0, 0, 100},
};

static const ModuleDef kModules[] = {
    {"ECM", "EngineControl", 0x7E0, 0x7E8, kEcmPids, sizeof(kEcmPids), nullptr, 0,
     0x07,        // misfire, fuel, CCM supported (MEASURED)
     0xE5,        // CAT, EVAP, O2S, HTR, EGR supported (MEASURED)
     0x00, 0xA5,  // stock: byte B all complete, D = CAT EVAP O2S EGR incomplete (MEASURED 81 07 E5 A5)
     0x00,        // after Mode 04, misfire/fuel/CCM showed complete again (MEASURED)
     true, "10MM SOCKET GONE", 0x00000010,   // PLACEHOLDER: Mode 09 not captured yet
     0, 0.0f, 14.400f, 12.72f, 0, 0x01,    // PID 1C: OBD II (MEASURED)
     kM06, sizeof(kM06) / sizeof(kM06[0])},
    {"TCM", "TransmissionCtl", 0x7E1, 0x7E9, kTcmPids, sizeof(kTcmPids), nullptr, 0,
     0x04, 0x00, 0x00, 0x00, 0x00,           // TCM: CCM only, complete (MEASURED 00 04 00 00)
     false, "  CANT FIND IT  ", 0x00000000,
     12, 2.0f, 14.662f, 13.0f, -1, 0x0D,   // RPM +12, ECT +2 C, own voltage, TSS -1 s; PID 1C JOBD+EOBD+OBD II (MEASURED)
     nullptr, 0},
};

static const FaultDef kFaults[] = {
    // P0444: circuit check right after start (MEASURED behaviour from the counters).
    {"P0444", "EVAP purge valve circuit open", 0, {P(0x0444)}, 1, Trigger::AfterStart, Effect::PurgeOpen,
     true, -1, 0, 0x04, false, PermClear::DriveCycle, true},
    // P0102 + P0113 together = MAF/IAT connector off (IAT is in the MAF on this engine). MEASURED codes.
    {"MAFIAT", "MAF/IAT connector unplugged (P0102 + P0113)", 0, {P(0x0102), P(0x0113)}, 2, Trigger::Continuous,
     Effect::MafIatUnplugged, true, -1, 0, 0xE5, true, PermClear::DriveCycle, true},
    // P0603: KAM lost (battery off). LTFT reads 0 after it (MEASURED pattern). Logged as a key-on check.
    {"P0603", "Keep-alive memory lost (P0603)", 0, {P(0x0603)}, 1, Trigger::AtKeyOn, Effect::KamLost,
     true, -1, 0, 0x00, false, PermClear::DriveCycle, true},
    // ECT circuit high: not seen on this car, INFERRED (generic, same behaviour as the Impala).
    {"P0118", "ECT circuit high, reads -40 C (inferred)", 0, {P(0x0118)}, 1, Trigger::Continuous,
     Effect::EctOpenHigh, true, -1, 0, 0xFF, true, PermClear::DriveCycle, false},
    // ECM goes silent; TCM logs U0100 (MEASURED code on this car's TCM).
    {"ECMOFF", "ECM drops off the bus (TCM sets U0100)", 1, {U(0x0100)}, 1, Trigger::CommLoss, Effect::EcmOffline,
     false, -1, 0, 0x00, false, PermClear::KeyCycle, true},
    // P0340 camshaft position sensor circuit (Greg, Dec 19, 2026):
    // CCM shows incomplete and crank stretches from 0.9 s to 5 s
    // while the ECM syncs on the crank sensor alone.
    {"P0340", "Camshaft position sensor circuit (P0340), long crank", 0, {P(0x0340)}, 1,
     Trigger::Continuous, Effect::CamSensorFault, true, -1, 0, 0x00, false,
     PermClear::DriveCycle, false, true},
};

static const StockDtc kStock[] = {
    {0, P(0x0444), true, true, true, PermClear::DriveCycle},     // current + pending + permanent (MEASURED)
    {0, P(0x0603), false, false, true, PermClear::DriveCycle},   // permanent leftovers (MEASURED)
    {0, P(0x0102), false, false, true, PermClear::DriveCycle},
    {0, P(0x0113), false, false, true, PermClear::DriveCycle},
    {1, U(0x0100), false, false, true, PermClear::KeyCycle},
    {1, U(0x0073), false, false, true, PermClear::KeyCycle},
};
static const char* const kStockOn[] = {"P0444"};   // connector still off on the car

// P0444 freeze frame: every value MEASURED except where noted.
static void stockFF(LiveState& s) {
  s.keyOn = true; s.running = true;
  s.fuelSys1 = 1; s.fuelSys2 = 0;        // OL / not used
  s.loadPct = 25.5f; s.ectC = 47; s.stft[0] = 0; s.ltft[0] = 0;
  s.rpm = 1137; s.vssKph = 0; s.timingDeg = 7.0f; s.iatC = 25; s.mafGs = 3.85f;
  s.tpAbsPct = 7.1f;
  s.o2v[1] = 0.270f; s.o2trimUsed[1] = false;   // trim byte FF (shows 99.22 %)
  s.timeSinceStartS = 5; s.distMilKm = 0;
  s.lambdaWb = 1.006f; s.wbVolt = 2.251f;
  s.purgePct = 0; s.fuelLevelPct = 2.7f; s.warmups = 0; s.distClearKm = 0; s.evapPa = 0;
  s.baroKpa = 100; s.catC[0] = 4.0f; s.moduleV = 14.480f; s.absLoadPct = 20.4f;
  s.eqCmd = 1.101f; s.tpRelPct = 2.0f; s.tpBPct = 7.5f; s.appDPct = 0; s.appEPct = 0;
  s.tacCmdPct = 7.1f; s.minMil = 0; s.minClear = 2;
  s.ambientC = 25;   // INFERRED (PID 46 not supported anyway)
}

}  // namespace versa

extern const Profile kVersa;
const Profile kVersa = {
    "versa", "2012 Nissan Versa 1.6 (gas, CVT)", "2012 Versa 1.6", "3N1CN7AP3CL500456", true,
    FuelType::Gasoline, false,
    0x03,                 // PID 13: B1S1, B1S2
    0x01,                 // PID 1C default (per-module override above)
    {0, 0, 0, 0},         // no PID 4F
    0x55,                 // ISO-TP pad byte: INFERRED (not captured)
    versa::kModules, 2, versa::kFaults, sizeof(versa::kFaults) / sizeof(versa::kFaults[0]),
    versa::kStock, sizeof(versa::kStock) / sizeof(versa::kStock[0]), versa::kStockOn, 1,
    {
        // ---- warm-ish idle, MEASURED at ECT 50 C ~160 s after start ----
        900, 4200, 250,          // idle rpm (MEASURED); no-load max, cold fast-idle add (INFERRED)
        20.0f, 15.7f, 2.4f,      // load %, abs load %, MAF g/s (MEASURED)
        30.0f, 100.0f, 11.0f,    // MAP (not reported; INFERRED, model only), baro (MEASURED), timing deg (MEASURED)
        5.1f, 2.4f, 0.4f, 5.1f,  // TP abs, TP rel (MEASURED); TP B offset, TAC (INFERRED from the FF relationship)
        0, 100, 0, 100,          // APP D/E rest (MEASURED 0) and max (INFERRED)
        {5.47f, 0}, {0, 0},      // STFT B1 (MEASURED), LTFT B1 0 after KAM loss (MEASURED)
        0.996f, 1.101f,          // commanded EQ warm (MEASURED), cold (MEASURED in FF)
        {0.27f, 0}, 0.0f, false, {0, 0},   // rear O2 0.27 V (MEASURED), trim byte FF
        0.66f, 8.2f, 3.5f, 6.3f, 1.042f, {0, 0.28f, 0, 0},  // KOEO MAF, TP abs, rel, TAC, lambda, rear O2 (MEASURED)
        true,                    // KOEO timing raw FF (MEASURED)
        27.0f, 0.0f,             // IAT (MEASURED), no IAT2
        true, 4.0f, 4.0f,        // cat temp: constant 4.0 C placeholder the ECM sends (MEASURED)
        0.0f, 0.0f,              // purge/evap stay 0 (P0444 open circuit) (MEASURED)
        0.0f, 0.0f, 0.0f,        // no fuel-pressure PIDs
        40.0f,                   // closed-loop ECT threshold (INFERRED; car was CL at 50 C)
        50.0f, 25.0f, 3.1f, 0.0f, true,   // stock ECT 50 C, ambient, fuel 3.1 % (MEASURED), running
    },
    nullptr,
    versa::stockFF, P(0x0444), 0,
    {160, 0, 0, 0, 4, 2, 0, 0},   // TSS 160 s, MIL/clear distance 0, warm-ups 0, 4 min since clear, 2 min MIL (MEASURED)
    15.0f, 85.0f,                 // EVAP monitor fuel window (INFERRED, typical Nissan) - at 3.1 % EVAP never completes
    0.0f, true,                   // pedal rest 0, VSS drives rpm
    0.9f,                         // normal crank 0.9 s like the others (5 s with P0340)
    true,                         // Mode 04 sets P1000, all monitors incomplete
};

}  // namespace obdsim
