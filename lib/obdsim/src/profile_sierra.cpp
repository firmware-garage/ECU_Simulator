// profile_sierra.cpp - 2018 GMC Sierra 2500HD, 6.6 L Duramax L5P diesel.
//
// Source: Autel MS906 Pro generic OBD, November 10, 2026, warm idle (~160 s after start,
// ECT 81 C). Responders 0x7E8 ECM, 0x7EA (TCM, voltage + PTO only), 0x7EE
// (unidentified - voltage + EI-AECD #1 only). Units on the Autel were
// imperial; the conversions to the metric J1979 units are noted per value.
// Readiness bytes, Mode 07/0A and the freeze frame were NOT captured: those
// are INFERRED below and flagged in the README's "next capture" list.
//
// VIN: firmware 1GT12TEY9JF500123. WMI 1GT (GMC truck), VDS 12TEY
// (Sierra 2500HD, L5P), year J = 2018, plant F (Flint). Serial replaced with
// 500123, check digit recalculated (= 9).
#include "obdsim.h"

namespace obdsim {
namespace sierra {

#include "sierra_aecd.inc"

// Fixed raw payloads (values that don't move on a bench)
static const uint8_t k63[2] = {0x04, 0xDB};   // reference torque 1243 Nm = 916.79 lb-ft (MEASURED)
// PID 85 NOx control: A support (demanded rate, tank, warning time), BC avg
// consumption n/a, DE demanded 0.13 L/h (0.035 gal/h MEASURED; 0.005 L/h/bit),
// F tank 37.3 % (MEASURED, raw 95), G-J 35216 s with NOx warning (9h46m56s MEASURED).
static const uint8_t k85[10] = {0x0E, 0x00, 0x00, 0x00, 0x1A, 0x5F, 0x00, 0x00, 0x89, 0x90};
// PID 8B aftertreatment: regen not in progress, type active, trigger 72.2 %
// (raw 184), average 708 min (11h48m) and 500 km (310.69 mi) between regens.
// Field values MEASURED; the 1 km/bit distance scaling is INFERRED - check it
// against the Autel's raw view next capture.
static const uint8_t k8B[7] = {0x7F, 0x02, 0xB8, 0x02, 0xC4, 0x01, 0xF4};

static const RawPid kEcmRaw[] = {
    {0x63, k63, 2},     {0x81, kEcm81, 41}, {0x82, kEcm82, 41}, {0x85, k85, 10},
    {0x89, kEcm89, 41}, {0x8A, kEcm8A, 41}, {0x8B, k8B, 7},
};
static const RawPid kEeeRaw[] = {{0x81, kEee81, 41}};

// Seen on the screens. Captured but not modeled yet (layouts not verified):
// 86 (PM sensor), 8C (wide-range O2), 94 (SCR inducement), 98 (EGT sensor 5+).
// PID 73 exhaust pressure was NOT in the capture; added Dec 19, 2026
// on Greg's call - GM shows an exhaust pressure sensor in the L5P ECM
// pinout, and the KOEO MAP/BARO/EBP correlation lesson translates to
// most makes whether or not this truck serves it on generic OBD.
static const uint8_t kEcmPids[] = {0x01, 0x04, 0x05, 0x0A, 0x0B, 0x0C, 0x0D, 0x1C, 0x1F, 0x21, 0x2F,
                                   0x30, 0x31, 0x33, 0x42, 0x46, 0x4A, 0x4F, 0x51, 0x5C, 0x5D, 0x5E,
                                   0x61, 0x62, 0x63, 0x65, 0x68, 0x69, 0x6A, 0x6B, 0x6D, 0x70, 0x71,
                                   0x73, 0x77, 0x78, 0x7A, 0x7F, 0x81, 0x82, 0x83, 0x85, 0x89, 0x8A, 0x8B};
static const uint8_t kTcmPids[] = {0x01, 0x1E, 0x42};   // PTO status via PID 1E: INFERRED PID choice
static const uint8_t kEeePids[] = {0x01, 0x42, 0x81};

// Mode 06 (fabricated Dec 22, 2026 at Greg's request, IDs verified
// against GM's Mode $06 definitions: PM filter monitor bank 1 is
// OBDMID $B2 on GM, not the generic $B0; boost $85, NOx catalyst
// $98). Values INFERRED/plausible, no capture. The $B2 records tell
// the exhaust story: near-fault before a service regen, healthy
// after (regenValue). Mode 08 TID $02 runs the regen itself.
static const Mode06Test kM06[] = {
    // B2/F8 DPF high differential pressure, UASID $17 = 0.01 kPa/bit
    {0xB2, 0xF8, 0x17, 480, 0, 500, 0, Effect::None, 120},
    // B2/F0 DPF efficiency, kPa
    {0xB2, 0xF0, 0x17, 460, 0, 500, 0, Effect::None, 110},
    // B2/F1 regen frequency / soot mass, UASID $36 = 0.01 g/bit
    {0xB2, 0xF1, 0x36, 3800, 0, 4500, 0, Effect::None, 600},
    // B2/E0,E1 post-injection temperature deviation counts, UASID $24
    {0xB2, 0xE0, 0x24, 12, 0, 100},
    {0xB2, 0xE1, 0x24, 9, 0, 100},
    // B2/F7 total not-functional failure counts
    {0xB2, 0xF7, 0x24, 3, 0, 50},
    // 85/B3 underboost monitoring counts; 85/B7 boost slow response kPa
    {0x85, 0xB3, 0x24, 4, 0, 100},
    {0x85, 0xB7, 0x17, 180, 0, 400},
    // 98/90 SCR NOx efficiency, UASID $84 signed 0.001/bit
    {0x98, 0x90, 0x84, 920, 700, 1000},
    // 98/91 DEF quality, same scaling
    {0x98, 0x91, 0x84, 960, 700, 1000},
};

static const ModuleDef kModules[] = {
    {"ECM", "EngineControl", 0x7E0, 0x7E8, kEcmPids, sizeof(kEcmPids), kEcmRaw, 7,
     0x07,        // MIS FUEL CCM
     0xEB,        // NMHC, NOx/SCR, boost, EGS, PM, EGR (compression set) - INFERRED for an L5P
     0x00, 0x41,  // stock: NMHC + PM incomplete 17 mi after a clear - INFERRED
     0x00, true, "   CONTINUITY   ", 0x00000000,
     0, 0.0f, 13.923f, 12.5f, 0, 0x01,   // run voltage MEASURED; KOEO INFERRED
     kM06, sizeof(kM06) / sizeof(kM06[0])},
    {"TCM", "TransmissionCtl", 0x7E2, 0x7EA, kTcmPids, sizeof(kTcmPids), nullptr, 0,
     0x04, 0x00, 0x00, 0x00, 0x00, false, "     MEMORY     ", 0x00000001,
     0, 0.0f, 13.886f, 12.5f, 0, 0x01, nullptr, 0},
    {"GPCM", "GlowPlugControl", 0x7E6, 0x7EE, kEeePids, sizeof(kEeePids), kEeeRaw, 1,
     0x04, 0x00, 0x00, 0x00, 0x00, false, "   REFLECTION   ", 0x00000010,
     0, 0.0f, 13.809f, 12.5f, 0, 0x01, nullptr, 0},
};

static const FaultDef kFaults[] = {
    // P1339 glow plug cylinder 2: tested during the glow cycle at key-on.
    // 1st key cycle pending (no MIL), 2nd confirmed + permanent. Code MEASURED;
    // the key-on timing is the planned behaviour.
    {"P1339", "Glow plug cylinder 2 circuit (P1339)", 0, {P(0x1339)}, 1, Trigger::AtKeyOn, Effect::GlowPlug,
     true, -1, 0, 0x00, false, PermClear::DriveCycle, true},
    {"P0118", "ECT circuit high, reads -40 C (inferred)", 0, {P(0x0118)}, 1, Trigger::Continuous,
     Effect::EctOpenHigh, true, -1, 0, 0xFF, true, PermClear::DriveCycle, false},
    {"ECMOFF", "ECM drops off the bus (TCM sets U0100) (inferred)", 1, {U(0x0100)}, 1, Trigger::CommLoss,
     Effect::EcmOffline, false, -1, 0, 0x00, false, PermClear::KeyCycle, false},
    // P0471 exhaust pressure range/performance: EBP skewed +15 kPa,
    // caught by the KOEO correlation check against MAP/BARO/boost
    // before cranking. Checked at key-on like the glow plug fault.
    {"P0471", "Exhaust pressure sensor skewed, fails KOEO correlation (P0471)", 0, {P(0x0471)}, 1,
     Trigger::AtKeyOn, Effect::EbpSkew, true, -1, 0, 0x08, false, PermClear::DriveCycle, false},
};

static const StockDtc kStock[] = {
    {0, P(0x1339), true, true, true, PermClear::DriveCycle},   // "1 DTC" MEASURED; tiers INFERRED
};
static const char* const kStockOn[] = {"P1339"};

// INFERRED freeze frame: taken during the key-on glow cycle on a cold
// morning (51 F), engine not yet cranked, battery sagging under the plugs.
static void stockFF(LiveState& s) {
  s.keyOn = true; s.running = false;
  s.ectC = 10.6f; s.oilC = 10.6f; s.iatC = 10.6f; s.ambientC = 10.6f;
  s.rpm = 0; s.vssKph = 0; s.loadPct = 0; s.moduleV = 11.6f; s.baroKpa = 100; s.mapKpa = 100;
  s.fuelPressKpa = 408; s.railActKpa = 276; s.railCmdKpa = 0; s.fuelLevelPct = 37.6f;
  s.timeSinceStartS = 0; s.distMilKm = 0; s.distClearKm = 28.0f; s.warmups = 2;
  for (int i = 0; i < 3; i++) s.iatSensC[i] = 10.6f;
  for (int i = 0; i < 2; i++) { s.cacC[i] = 10.6f; s.egrTempC[i] = 10.6f; }
  for (int i = 0; i < 4; i++) s.egtC[i] = 10.6f;
  s.boostActKpa = s.boostCmdKpa = 100; s.vgtActPct = s.vgtCmdPct = 15; s.glowLamp = true;
}

// Warm idle, MEASURED (imperial -> metric conversion in the comment).
static const DieselCal kDiesel = {
    -11.0f,                         // oil 158 F = 70 C vs ECT 81 C -> oil = ECT - 11
    {41.0f, 49.0f, 64.0f},          // IAT 1/2/3: 105.8 / 120.2 / 147.2 F
    {64.0f, 48.0f},                 // CAC: 147.2 / 118.4 F
    {124.0f, 108.0f},               // EGR temp: 255.2 / 226.4 F
    {170.4f, 113.9f, 125.6f, 125.6f},  // EGT 338.72 / 237.02 / 258.08 F; sensor 4 INFERRED = 3
    0.958f,                         // fuel rate 0.253 gal/h
    -1.04f,                         // injection timing
    2.0f, 11.0f,                    // driver demand / actual torque %
    32530.0f, 32280.0f, 29.0f,      // rail actual 4718.08 psi, commanded 4681.82 psi, temp 84.2 F
    29240.0f,                       // rail B 4240.9 psi
    99.2f, 102.7f, 96.1f,           // boost actual 14.39 / commanded 14.89 psi, MAP 13.94 psi (abs)
    63.1f, 63.5f, 25.1f,            // VGT actual / commanded, EGR %
    0.62f, {180.0f, 0.0f},          // DPF delta 0.09 psi, NOx B1S1 / B1S2 ppm
    37.3f, 0.13f, 100.0f, 74.5f,    // reagent tank, rate, intake-air-flow cmd / position
    72.2f,                          // regen trigger
    408.0f,                         // lift pump 59.18 psi
    276.0f, 15.0f,                  // KOEO rail 40 psi, KOEO VGT (INFERRED)
    6.0f,                           // glow lamp ~6 s at 51 F (MEASURED)
};

}  // namespace sierra

extern const Profile kSierra;
const Profile kSierra = {
    "sierra", "2018 GMC Sierra 2500HD 6.6 Duramax L5P (diesel)", "2018 Sierra 2500 L5P", "1GT12TEY9JF500123", true,
    FuelType::Diesel, true,
    0x00, 0x01,
    {0, 0, 0, 43},   // PID 4F: MAP max 430 kPa (Autel MAP range 0-62.37 psi) - INFERRED from the range
    0xAA,
    sierra::kModules, 3, sierra::kFaults, sizeof(sierra::kFaults) / sizeof(sierra::kFaults[0]),
    sierra::kStock, 1, sierra::kStockOn, 1,
    {
        600, 2800, 200,          // idle 600 rpm (MEASURED); max no-load, cold add INFERRED
        9.8f, 9.8f, 0, 96.1f, 100.0f, 0,  // load 9.8 % (MEASURED), MAP, baro 14.5 psi
        0, 0, 0, 0,
        0, 0, 9.4f, 45.0f,       // APP E rest 9.4 % (MEASURED), max INFERRED
        {0, 0}, {0, 0}, 1.0f, 1.0f,
        {0, 0}, 0.0f, false, {0, 0},
        0, 0, 0, 0, 1.0f, {0, 0, 0, 0}, false,
        41.0f, 0.0f, false, 0, 0, 0, 0, 0, 0, 0,
        40.0f,
        81.0f, 27.0f, 37.6f, 0.0f, true,   // ECT 177.8 F, ambient 80.6 F, fuel 37.6 %
    },
    &sierra::kDiesel,
    sierra::stockFF, P(0x1339), 0,
    {160, 28.0f, 28.0f, 2, 0, 0, 10962800u, 3022182u},   // TSS 160 s, 17.4 mi, 2 warm-ups; run 3045h13m20s, idle 839h29m42s
    0.0f, 0.0f,
};

}  // namespace obdsim
