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
// The truck's story (Greg, Dec 19, 2026; faults split Dec 20):
// underboost P0299 plus lean on both banks P0171/P0174, all
// confirmed with the MIL on, as two separate toggles both starting
// ON. The lean fault is a vacuum leak: trims dramatic at low pedal
// (LTFT about +22% at 10% APP, STFT stacked on top, front O2s biased
// low, lambda ~1.11) trending toward normal as APP rises. At 0 APP
// and 0 VSS the lean fault stalls it: about 2 s after start the
// red/green run LEDs flicker with rpm sagging, then it dies to
// solid red, rpm 0, key still on. The underboost fault alone caps
// actual boost near baro while the command climbs, no stall, trims
// normal. Switching a toggle off is that fault's repair; codes stay
// until cleared and driven out.
#include "obdsim.h"

namespace obdsim {
namespace raptor {

// Greg's PCM list, Dec 19, 2026 (UNMEASURED, plausible for the
// platform). No MAF PID 10: EcoBoost is speed-density, MAP-based.
static const uint8_t kEcmPids[] = {0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0B, 0x0C, 0x0D, 0x0E,
                                   0x0F, 0x11, 0x13, 0x15, 0x19, 0x1C, 0x1F, 0x21, 0x23, 0x24, 0x28, 0x2E,
                                   0x2F, 0x30, 0x31, 0x32, 0x33, 0x34, 0x38, 0x3C, 0x3D, 0x3E, 0x3F, 0x42, 0x43, 0x44,
                                   0x45, 0x46, 0x47, 0x49, 0x4A, 0x4C, 0x68, 0x6F, 0x70};
// Greg's TCM list was Ford enhanced (Mode 22) PIDs 1674, 1E12, 1E14,
// 1E16, 1E19, 1E1C, 1E23, 1E24 - not generic Mode 01, and this firmware
// does not speak Mode 22. Generic TCM list below is INFERRED.
static const uint8_t kTcmPids[] = {0x01, 0x05, 0x0C, 0x0D, 0x42};

// Mode 06 (Greg's chart, Dec 20, 2026; all INFERRED, no capture).
// Values are the chart's NEAR_FAIL column: every monitor close to its
// limit, none failed, on a truck that already has codes. Two groups
// report a FAIL value while their fault toggle is active instead:
// MID 85 TID 80 (boost pressure control bank 1, error in psi) fails
// at 5.2 while P0299 is on,
// and fuel-system MID 81/82 TID 84/85 fail past their limits while
// the lean fault is on. UASID scalings are best-effort inferred; the
// value/limit margins are the chart's either way. Supported-MID
// bitmasks derive from this table: CC000001 / C0000C79 / CC000001 /
// 00000001 / F0000001 / FE000000. MID corrections after Greg's Autel
// screenshots Dec 20, 2026: boost at standardized 85 (chart said 71,
// secondary air), VVT at 35/36 (an earlier transcription had B1/B2,
// which the Autel reported as particulate-matter-filter monitors),
// and no thermostat record - it has no standardized MID (A8 read as
// cylinder 7 misfire, 74 as secondary air, E1 as DPF delta
// pressure), so it waits on Greg finding the real Ford ID.
static const Mode06Test kM06[] = {
    {0x01, 0x80, 0x84, 230, 65286, 250},  // 0.23 mA, limits -0.25..0.25
    {0x01, 0x81, 0x0F, 285, 10, 300},  // heater current 2.85 A, limits 0.10..3.00
    {0x02, 0x07, 0x0B, 335, 0, 350},  // 0.335 V, limits 0..0.35
    {0x02, 0x08, 0x0B, 575, 550, 1100},  // 0.575 V, limits 0.55..1.1
    {0x02, 0x82, 0x10, 425, 0, 450},  // 425 ms, limits 0..450
    {0x05, 0x80, 0x84, 65306, 65286, 250},  // -0.23 mA, limits -0.25..0.25
    {0x05, 0x81, 0x0F, 288, 10, 300},  // heater current 2.88 A, limits 0.10..3.00
    {0x06, 0x07, 0x0B, 338, 0, 350},  // 0.338 V, limits 0..0.35
    {0x06, 0x08, 0x0B, 570, 550, 1100},  // 0.57 V, limits 0.55..1.1
    {0x06, 0x82, 0x10, 430, 0, 450},  // 430 ms, limits 0..450
    {0x21, 0x81, 0x05, 22282, 0, 24576},  // 0.68 vs 0.75 max: lean-cooked cat, near P0420
    {0x22, 0x81, 0x05, 23265, 0, 24576},  // 0.71 vs 0.75 max: near P0430
    {0x3A, 0x80, 0x81, 64516, 57344, 64586},  // -1020 Pa, limits -8192..-950
    {0x3B, 0x81, 0x81, 64726, 57344, 64786},  // -810 Pa, limits -8192..-750
    {0x3C, 0x8C, 0x81, 64216, 60555, 64291},  // -1320 Pa, limits -4981..-1245
    {0x3D, 0x83, 0x81, 2350, 57344, 2490},  // 2350 Pa, limits -8192..2490
    {0x3D, 0x84, 0x81, 2040, 1992, 8191},  // 2040 Pa, limits 1992..8191
    {0x41, 0x80, 0x04, 400, 350, 3200},  // 0.4 A, limits 0.35..3.2
    {0x42, 0x80, 0x04, 300, 250, 2500},  // 0.3 A, limits 0.25..2.5
    {0x45, 0x80, 0x04, 390, 350, 3200},  // 0.39 A, limits 0.35..3.2
    {0x46, 0x80, 0x04, 290, 250, 2500},  // 0.29 A, limits 0.25..2.5
    {0x81, 0x84, 0xAF, 1410, 64036, 1500, 1800, Effect::LeanBanks},  // 14.1 %, fail 18.0, limits -15..15
    {0x81, 0x85, 0x2F, 1120, 0, 1200, 1450, Effect::LeanBanks},  // 11.2 %, fail 14.5, limits 0..12
    {0x82, 0x84, 0xAF, 1390, 64036, 1500, 1700, Effect::LeanBanks},  // 13.9 %, fail 17.0, limits -15..15
    {0x82, 0x85, 0x2F, 1140, 0, 1200, 1420, Effect::LeanBanks},  // 11.4 %, fail 14.2, limits 0..12
    {0xA1, 0x0B, 0x24, 5, 0, 1200},  // 5 counts, limits 0..1200
    {0xA1, 0x0C, 0x24, 9, 0, 65535},  // 9 counts, limits 0..65535
    {0xA2, 0x0B, 0x24, 0, 0, 1200},  // 0 counts, limits 0..1200
    {0xA2, 0x0C, 0x24, 0, 0, 65535},  // 0 counts, limits 0..65535
    {0xA3, 0x0B, 0x24, 0, 0, 1200},  // 0 counts, limits 0..1200
    {0xA3, 0x0C, 0x24, 0, 0, 65535},  // 0 counts, limits 0..65535
    {0xA4, 0x0B, 0x24, 0, 0, 1200},  // 0 counts, limits 0..1200
    {0xA4, 0x0C, 0x24, 0, 0, 65535},  // 0 counts, limits 0..65535
    {0xA5, 0x0B, 0x24, 3, 0, 1200},  // 3 counts, limits 0..1200
    {0xA5, 0x0C, 0x24, 5, 0, 65535},  // 5 counts, limits 0..65535
    {0xA6, 0x0B, 0x24, 2, 0, 1200},  // 2 counts, limits 0..1200
    {0xA6, 0x0C, 0x24, 4, 0, 65535},  // 4 counts, limits 0..65535
    {0xA7, 0x0B, 0x24, 0, 0, 1200},  // 0 counts, limits 0..1200
    {0xA7, 0x0C, 0x24, 0, 0, 65535},  // 0 counts, limits 0..65535
    {0x85, 0x80, 0x84, 4200, 61036, 4500, 5200, Effect::Underboost},  // boost error 4.2 psi, fail 5.2, limits -4.5..4.5
    {0x35, 0x82, 0x04, 4200, 0, 8500},  // 4.2 deg, limits 0..8.5
    {0x35, 0x83, 0x04, 4500, 0, 8500},  // 4.5 deg, limits 0..8.5
    {0x36, 0x82, 0x04, 4300, 0, 8500},  // 4.3 deg, limits 0..8.5
    {0x36, 0x83, 0x04, 4400, 0, 8500},  // 4.4 deg, limits 0..8.5
};

static const ModuleDef kModules[] = {
    {"PCM", "PowertrainCtl", 0x7E0, 0x7E8, kEcmPids, sizeof(kEcmPids), nullptr, 0,
     0x07, 0xE5,   // MIS FUEL CCM; CAT EVAP O2S HTR EGR/VVT supported (INFERRED)
     0x02, 0xE5,   // stock: fuel monitor + byte C incomplete, fault active
     0x02,         // after Mode 04 fuel monitor incomplete (INFERRED)
     true, "FORD-35HO-2017", 0x00000000,   // CALID/CVN PLACEHOLDER
     0, 0.0f, 14.4f, 12.6f, 0, 0x0B, kM06, sizeof(kM06) / sizeof(kM06[0])},
    {"TCM", "TransmissionCtl", 0x7E1, 0x7E9, kTcmPids, sizeof(kTcmPids), nullptr, 0,
     0x04, 0x00, 0x00, 0x00, 0x00, false, "CALID-PLACEHOLDR", 0x00000000,
     0, 0.0f, 14.4f, 12.6f, 0, 0x0B, nullptr, 0},
};

static const FaultDef kFaults[] = {
    // The truck as it arrives: both toggles on, three codes. Split
    // Dec 20, 2026 at Greg's direction so each fault can be taught
    // alone: underboost caps actual boost and fails Mode 06 85/80;
    // the lean fault is a vacuum leak (trims worst at low APP, fading
    // as the pedal opens), stalls at idle, and fails Mode 06 81/82.
    {"P0299", "Underboost, actual boost capped near baro (P0299)", 0,
     {P(0x0299)}, 1, Trigger::Continuous, Effect::Underboost,
     true, -1, 0, 0x01, false, PermClear::DriveCycle, false, true},  // blocks catalyst + CCM
    {"LEAN", "Lean both banks, vacuum leak, stalls at idle (P0171/P0174)", 0,
     {P(0x0171), P(0x0174)}, 2, Trigger::Continuous, Effect::LeanBanks,
     true, -1, 0, 0x01, true, PermClear::DriveCycle, false},  // blocks catalyst + fuel system
    {"P0118", "ECT circuit high, reads -40 C (generic)", 0, {P(0x0118)}, 1, Trigger::Continuous,
     Effect::EctOpenHigh, true, -1, 0, 0xFF, true, PermClear::DriveCycle, false},
};
static const char* const kStockFaultsOn[] = {"P0299", "LEAN"};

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
    raptor::kStockFaultsOn, 2,
    {
        // ---- warm idle, all INFERRED (no capture) ----
        650, 5500, 350,           // idle, no-load max, cold add rpm
        18.0f, 14.0f, 4.2f,       // load, abs load, MAF (internal; no PID 10)
        32.0f, 101.0f, 8.0f,      // MAP, baro, timing
        14.0f, 4.0f, 0.0f, 6.0f,  // TP abs, rel, TP B offset, TAC
        14.0f, 92.0f, 7.0f, 46.0f,// APP D/E rest and max
        {1.0f, -1.0f}, {2.0f, 1.0f},  // healthy trims; lean fault overrides in the model
        1.0f, 1.05f,              // EQ commanded, cold
        {0.65f, 0.70f}, 0.70f, false, {0.0f, 0.0f},  // rear O2 steady volts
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
    0.9f,                    // normal crank
    true,                    // Mode 04 sets P1000 until drive cycle completes (Ford)
};

}  // namespace obdsim
