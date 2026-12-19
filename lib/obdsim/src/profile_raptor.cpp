// profile_raptor.cpp - 2017 Ford F-150 Raptor, 3.5 L HO EcoBoost V6
// (twin turbo, direct + port injection), 10R80 automatic.
//
// Source: NO CAPTURE. Greg started this profile Dec 19, 2026 and asked
// for it to be built out from what we already know, so every value here
// is INFERRED unless marked otherwise. Replace with a capture when one
// exists; the PID list Greg supplied is kept as-is for the PCM.
//
// VIN: WMI/VDS/year/plant kept so the tool decodes a 2017 Raptor
// (1FT Ford truck USA, W1RG Raptor SuperCrew 4WD HO 3.5, H = 2017,
// F = Dearborn); serial replaced with 500679 and check digit
// recalculated (= 2), per the repo rule. The scraped VIN Greg pasted
// is not stored here.
//
// The truck's story (Greg, Dec 19, 2026): underboost P0299 plus lean
// on both banks P0171/P0174, all confirmed with the MIL on. Live data
// shows it: LTFT +18/+19 %, STFT another +12/+13 % on top, front O2s
// biased low, wideband lambda ~1.13, commanded boost climbing with
// pedal while actual boost stays near baro. At 0 APP and 0 VSS it
// stalls: about 2 s after start the red/green run LEDs flicker back
// and forth with rpm sagging, then it dies to solid red, rpm 0, key
// still on. Throttle above 10% keeps it running, trims still poor.
// The fault toggle starts ON; switching it off is the repair (trims
// normalize, no stall), codes stay until cleared and driven out.
#include "obdsim.h"

namespace obdsim {
namespace raptor {

// Greg's PCM list, Dec 19, 2026 (UNMEASURED, plausible for the
// platform). No MAF PID 10: EcoBoost is speed-density, MAP-based.
static const uint8_t kEcmPids[] = {0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0B, 0x0C, 0x0D, 0x0E,
                                   0x0F, 0x11, 0x13, 0x15, 0x19, 0x1C, 0x1F, 0x21, 0x23, 0x24, 0x28, 0x2E,
                                   0x2F, 0x30, 0x31, 0x32, 0x33, 0x3C, 0x3D, 0x3E, 0x3F, 0x42, 0x43, 0x44,
                                   0x45, 0x46, 0x47, 0x49, 0x4A, 0x4C, 0x68, 0x6F, 0x70};
// Greg's TCM list was Ford enhanced (Mode 22) PIDs 1674, 1E12, 1E14,
// 1E16, 1E19, 1E1C, 1E23, 1E24 - not generic Mode 01, and this firmware
// does not speak Mode 22. Generic TCM list below is INFERRED.
static const uint8_t kTcmPids[] = {0x01, 0x05, 0x0C, 0x0D, 0x42};

static const ModuleDef kModules[] = {
    {"PCM", "PowertrainCtl", 0x7E0, 0x7E8, kEcmPids, sizeof(kEcmPids), nullptr, 0,
     0x07, 0xE5,   // MIS FUEL CCM; CAT EVAP O2S HTR EGR/VVT supported (INFERRED)
     0x02, 0xE5,   // stock: fuel monitor + byte C incomplete, fault active
     0x02,         // after Mode 04 fuel monitor incomplete (INFERRED)
     true, "FORD-35HO-2017", 0x00000000,   // CALID/CVN PLACEHOLDER
     0, 0.0f, 14.4f, 12.6f, 0, 0x0B, nullptr, 0},
    {"TCM", "TransmissionCtl", 0x7E1, 0x7E9, kTcmPids, sizeof(kTcmPids), nullptr, 0,
     0x04, 0x00, 0x00, 0x00, 0x00, false, "CALID-PLACEHOLDR", 0x00000000,
     0, 0.0f, 14.4f, 12.6f, 0, 0x0B, nullptr, 0},
};

static const FaultDef kFaults[] = {
    // The truck as it arrives: one toggle, three codes, lean live
    // data and the idle stall all hang off this effect.
    {"LEANBOOST", "Underboost + lean both banks, stalls at idle (P0299/P0171/P0174)", 0,
     {P(0x0299), P(0x0171), P(0x0174)}, 3, Trigger::Continuous, Effect::LeanUnderboost,
     true, -1, 0, 0xFF, true, PermClear::DriveCycle, false},
    {"P0118", "ECT circuit high, reads -40 C (generic)", 0, {P(0x0118)}, 1, Trigger::Continuous,
     Effect::EctOpenHigh, true, -1, 0, 0xFF, true, PermClear::DriveCycle, false},
};
static const char* const kStockFaultsOn[] = {"LEANBOOST"};

// All three codes stored in every tier at load, MIL on.
static const StockDtc kStock[] = {
    {0, P(0x0299), true, true, true, PermClear::DriveCycle},
    {0, P(0x0171), true, true, true, PermClear::DriveCycle},
    {0, P(0x0174), true, true, true, PermClear::DriveCycle},
};

// Freeze frame for P0171: warm, closed loop, trims maxed, at the
// idle where it stalls. All INFERRED.
static void stockFF(LiveState& s) {
  s.keyOn = true; s.running = true;
  s.ectC = 92; s.fuelSys1 = 2; s.fuelSys2 = 2;
  s.rpm = 680; s.loadPct = 21.0f; s.absLoadPct = 17.0f; s.vssKph = 0; s.timingDeg = 8.0f;
  s.iatC = 28; s.iat2C = 34; s.ambientC = 25; s.mafGs = 4.4f; s.mapKpa = 34; s.baroKpa = 101;
  s.tpAbsPct = 14.0f; s.tpRelPct = 4.0f; s.tpBPct = 14.0f; s.tacCmdPct = 6.0f;
  s.appDPct = 14.0f; s.appEPct = 7.0f; s.fuelPressKpa = 400; s.railKpa = 3500; s.fuelLevelPct = 65;
  s.stft[0] = 12.0f; s.stft[1] = 13.0f; s.ltft[0] = 18.0f; s.ltft[1] = 19.0f;
  s.o2v[0] = 0.20f; s.o2v[1] = 0.65f; s.o2v[2] = 0.18f; s.o2v[3] = 0.70f;
  s.lambdaWb = 1.13f; s.eqCmd = 1.0f; s.catC[0] = s.catC[1] = 480; s.moduleV = 14.4f;
  s.boostCmdKpa = 101; s.boostActKpa = 101;
  s.timeSinceStartS = 240;
}

}  // namespace raptor

extern const Profile kRaptor;
const Profile kRaptor = {
    "raptor", "2017 Ford F-150 Raptor 3.5 HO EcoBoost (no capture)", "2017 F150 Raptor",
    "1FTFW1RG2HF500679", true,
    FuelType::Gasoline, false,
    0x33,              // PID 13: B1S1 B1S2 B2S1 B2S2 (INFERRED)
    0x0B, {0, 0, 0, 0},
    0x00,              // Ford pads with 00 (INFERRED)
    raptor::kModules, 2, raptor::kFaults, sizeof(raptor::kFaults) / sizeof(raptor::kFaults[0]),
    raptor::kStock, sizeof(raptor::kStock) / sizeof(raptor::kStock[0]),
    raptor::kStockFaultsOn, 1,
    {
        // ---- warm idle, all INFERRED (no capture) ----
        650, 5500, 350,           // idle, no-load max, cold add rpm
        18.0f, 14.0f, 4.2f,       // load, abs load, MAF (internal; no PID 10)
        32.0f, 101.0f, 8.0f,      // MAP, baro, timing
        14.0f, 4.0f, 0.0f, 6.0f,  // TP abs, rel, TP B offset, TAC
        14.0f, 92.0f, 7.0f, 46.0f,// APP D/E rest and max
        {1.0f, -1.0f}, {2.0f, 1.0f},  // healthy trims; lean fault overrides in the model
        1.0f, 1.05f,              // EQ commanded, cold
        {0.65f, 0.70f}, false, {0.0f, 0.0f},  // rear O2 steady volts
        0.0f, 14.0f, 4.0f, 6.0f, 1.35f, {0.45f, 0.65f, 0.45f, 0.70f},  // KOEO
        false,
        28.0f, 6.0f,              // IAT, IAT2 offset
        false, 0.0f, 480.0f,      // cat temp at idle
        12.0f, -80.0f,            // purge %, evap Pa
        400.0f, 3500.0f, 10.0f,   // low-side kPa, rail kPa, ethanol %
        40.0f,                    // closed loop above this ECT
        92.0f, 25.0f, 65.0f, 0.0f, true,   // ECT, ambient, fuel, APP stock; running at load
    },
    nullptr,
    raptor::stockFF, P(0x0171), 0,
    {240, 120, 850, 12, 180, 95, 0, 0},   // bookkeeping, INFERRED
    15.0f, 85.0f,            // EVAP monitor fuel window
    10.0f,                   // pedal drifts back to 10%, not zero (Greg, Dec 19)
    true,                    // VSS ramps rpm up too (restored Dec 19)
};

}  // namespace obdsim
