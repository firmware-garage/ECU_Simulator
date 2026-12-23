// profile_impala.cpp - 2016 Chevrolet Impala Limited LS Fleet, 3.6 L LFX V6
// (direct injection, flex-fuel capable), 6T70-family automatic.
//
// Source: Autel MS906 Pro generic OBD, November 12, 2026, after the G111
// ground repair. Warm idle 194-198 s after start. Responders 0x7E8 ECM,
// 0x7EA TCM, 0x7EB (low-side fuel pressure + voltage only: almost certainly
// the fuel pump driver module - INFERRED until its Mode 09 name is read).
//
// VIN: firmware 2G1WA5E36G1500789. WMI 2G1 (Chevrolet car, Canada), VDS
// WA5E3 (Impala Limited LS), year G = 2016, plant 1 (Oshawa). Serial replaced
// with 500789, check digit recalculated (= 6).
#include "obdsim.h"

namespace obdsim {
namespace impala {

// MEASURED lists. The ECM screens ended at PID 68: anything above is unknown.
static const uint8_t kEcmPids[] = {0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D,
                                   0x0E, 0x0F, 0x10, 0x11, 0x13, 0x14, 0x15, 0x18, 0x19, 0x1C, 0x1F, 0x21,
                                   0x23, 0x2E, 0x2F, 0x30, 0x31, 0x32, 0x33, 0x3C, 0x3D, 0x42, 0x43, 0x44,
                                   0x45, 0x46, 0x47, 0x49, 0x4A, 0x4C, 0x52, 0x68};
static const uint8_t kTcmPids[] = {0x01, 0x42};
static const uint8_t kFpmPids[] = {0x01, 0x0A, 0x42};

// Mode 06 MID 01 (MEASURED). TIDs 01-04 are thresholds (min = max = value).
// UASID 0x0A = 0.122 mV/bit: 0.6503 V = 0x14D2 etc. TIDs 05/06/91/92 zero
// because the O2 monitor hadn't run since the clear. UASID 0x10 (1 ms/bit)
// for the time TIDs is INFERRED.
static const Mode06Test kM06[] = {
    {0x01, 0x01, 0x0A, 0x14D2, 0x14D2, 0x14D2}, {0x01, 0x02, 0x0A, 0x14D2, 0x14D2, 0x14D2},
    {0x01, 0x03, 0x0A, 0x0A69, 0x0A69, 0x0A69}, {0x01, 0x04, 0x0A, 0x126B, 0x126B, 0x126B},
    {0x01, 0x05, 0x10, 0, 0, 0},                {0x01, 0x06, 0x10, 0, 0, 0},
    {0x01, 0x91, 0x10, 0, 0, 0},                {0x01, 0x92, 0x10, 0, 0, 0},
    // Catalyst monitors (INFERRED teaching values, Greg Dec 20, 2026):
    // MID 21/22 = bank 1/2, TID 81 = oxygen storage / efficiency index,
    // UASID 0x05 = 0.0000305/bit unitless ratio. Both banks are tired:
    // bank 1 at 0.68 and bank 2 at 0.71 against a 0.75 limit, close to
    // P0420/P0430 but not setting either. Higher index = weaker cat.
    {0x21, 0x81, 0x05, 11469, 0, 24590},   // 0.350 vs 0.750 max, healthy cat
    {0x22, 0x81, 0x05, 12452, 0, 24590},   // 0.380 vs 0.750 max, healthy cat
};

static const ModuleDef kModules[] = {
    {"ECM", "EngineControl", 0x7E0, 0x7E8, kEcmPids, sizeof(kEcmPids), nullptr, 0,
     0x07, 0xE5,      // MIS FUEL CCM; CAT EVAP O2S HTR EGR(=VVT on the LFX) supported (MEASURED)
     0x02, 0xE5,      // stock: FUEL incomplete, all of C incomplete (MEASURED xx 27 E5 E5)
     0x02,            // after Mode 04 the fuel monitor shows incomplete (MEASURED, ~3 min after clear)
     true, "CALID-PLACEHOLDR", 0x00000000,
     0, 0.0f, 14.507f, 12.6f, 0, 0x0B,   // KOEO voltage INFERRED (not captured); PID 1C JOBD+OBD II (MEASURED)
     kM06, sizeof(kM06) / sizeof(kM06[0])},
    {"TCM", "TransmissionCtl", 0x7E2, 0x7EA, kTcmPids, sizeof(kTcmPids), nullptr, 0,
     0x04, 0x00, 0x00, 0x00, 0x00, false, "CALID-PLACEHOLDR", 0x00000000,
     0, 0.0f, 14.519f, 12.6f, 0, 0x0B, nullptr, 0},
    {"FPCM", "FuelPumpControl", 0x7E3, 0x7EB, kFpmPids, sizeof(kFpmPids), nullptr, 0,
     0x04, 0x00, 0x00, 0x00, 0x00, false, "CALID-PLACEHOLDR", 0x00000000,
     0, 0.0f, 14.29f, 12.5f, 0, 0x0B, nullptr, 0},   // name INFERRED
};

static const FaultDef kFaults[] = {
    // P0118: MEASURED on this car (freeze frame ECT -40 C). Five-second rule.
    {"P0118", "ECT circuit high, reads -40 C", 0, {P(0x0118)}, 1, Trigger::Continuous, Effect::EctOpenHigh,
     true, -1, 0, 0xFF, true, PermClear::DriveCycle, true},
    // TCM fault that asks the ECM for the MIL via P0700 (INFERRED example).
    {"P0751", "Shift solenoid A performance (TCM, ECM sets P0700) (inferred)", 1, {P(0x0751)}, 1,
     Trigger::Continuous, Effect::ShiftSolA, true, 0, P(0x0700), 0x00, false, PermClear::DriveCycle, false},
    // G111-on-starter repair: ECM silent, the other two keep talking. U0100 INFERRED.
    {"ECMOFF", "ECM drops off the bus (TCM sets U0100) (inferred)", 1, {U(0x0100)}, 1, Trigger::CommLoss,
     Effect::EcmOffline, false, -1, 0, 0x00, false, PermClear::KeyCycle, false},
    // FPCM reads the low-side fuel pressure sensor; circuit high (open
    // ground / short to reference) pegs PID 0A at the 743 kPa sensor
    // limit in both FPCM and ECM, and the FPCM asks the ECM for the
    // MIL with P069E, the fuel-system twin of TCM P0700. INFERRED.
    {"P018D", "Fuel pressure sensor circuit high, FPCM requests MIL (P018D/P069E) (inferred)", 2, {P(0x018D)}, 1,
     Trigger::Continuous, Effect::FuelPressHigh, true, 0, P(0x069E), 0x00, true, PermClear::DriveCycle, false},
};

// P0118 stored in every tier when captured; the sensor was replaced, so the
// toggle starts OFF and ECT reads normal (MEASURED).
static const StockDtc kStock[] = {
    {0, P(0x0118), true, true, true, PermClear::DriveCycle},
};

// P0118 freeze frame: ECT -40 C MEASURED; the rest INFERRED (warm idle, a few
// seconds into the run, open loop on the fault).
static void stockFF(LiveState& s) {
  s.keyOn = true; s.running = true;
  s.ectC = -40;                                  // MEASURED
  s.fuelSys1 = 8; s.fuelSys2 = 8;                // INFERRED below here
  s.rpm = 720; s.loadPct = 22.0f; s.absLoadPct = 19.6f; s.vssKph = 0; s.timingDeg = 3.0f;
  s.iatC = 26; s.iat2C = 33; s.ambientC = 25; s.mafGs = 4.9f; s.mapKpa = 41; s.baroKpa = 99;
  s.tpAbsPct = 17.6f; s.tpRelPct = 7.8f; s.tpBPct = 17.6f; s.tacCmdPct = 10.6f;
  s.appDPct = 19.2f; s.appEPct = 9.4f; s.fuelPressKpa = 276; s.railKpa = 3980; s.fuelLevelPct = 87.5f;
  s.o2v[0] = 0.45f; s.o2v[1] = 0.095f; s.o2v[2] = 0.45f; s.o2v[3] = 0.605f;
  s.eqCmd = 1.0f; s.catC[0] = s.catC[1] = 460; s.moduleV = 14.5f; s.ethanolPct = 2.7f;
  s.timeSinceStartS = 5;
}

}  // namespace impala

extern const Profile kImpala;
const Profile kImpala = {
    "impala", "2016 Chevrolet Impala Limited 3.6 V6 (gas)", "2016 Impala Ltd 3.6", "2G1WA5E36G1500789", true,
    FuelType::Gasoline, false,
    0x33,              // PID 13: B1S1 B1S2 B2S1 B2S2 (MEASURED)
    0x0B, {0, 0, 0, 0},
    0xAA,              // GM pads with AA (INFERRED, typical of GM ECUs)
    impala::kModules, 3, impala::kFaults, sizeof(impala::kFaults) / sizeof(impala::kFaults[0]),
    impala::kStock, 1, nullptr, 0,
    {
        // ---- warm idle, MEASURED (raw bytes in the requirements note) ----
        711, 4500, 300,           // rpm 0x0B1C; max/cold add INFERRED
        22.0f, 19.6f, 4.91f,      // load 0x38, abs load 0x0032, MAF 0x01EB
        41.0f, 99.0f, 1.5f,       // MAP 0x29, baro 0x63, timing 0x83
        17.6f, 7.8f, 0.0f, 10.6f, // TP abs 0x2D, rel 0x14, TP B = TP (0x2D), TAC 0x1B
        19.2f, 85.0f, 9.4f, 42.0f,// APP D 0x31 / E 0x18 rest (MEASURED); max INFERRED
        {0.0f, -3.91f}, {-7.03f, -10.16f},  // STFT B1/B2 0x80/0x7B, LTFT 0x77/0x73
        0.999f, 1.05f,            // EQ 0x7FDF (MEASURED); cold INFERRED
        {0.095f, 0.605f}, 0.05f, true, {0.0f, 0.78f},  // rear O2 0x13/0x79 (FF trim), front trims 0x80/0x81
        0.0f, 17.6f, 7.8f, 10.6f, 1.0f, {0.45f, 0.095f, 0.45f, 0.605f},  // KOEO: not captured, INFERRED
        false,
        26.0f, 7.0f,              // IAT 0x42, IAT2 (PID 68 B1S2) 33 C
        false, 0.0f, 460.0f,      // cat temp 460 C at idle (0x1388)
        19.2f, -117.5f,           // purge 0x31, evap 0xFE2A
        276.0f, 3980.0f, 2.7f,    // low-side 0x5C (3 kPa/bit), rail 0x018E (10 kPa/bit), ethanol 0x07
        40.0f,
        85.0f, 25.0f, 87.5f, 0.0f, true,   // ECT 0x7D, ambient 0x41, fuel 0xDF
    },
    nullptr,
    impala::stockFF, P(0x0118), 0,
    {198, 0, 0, 0, 3, 3, 0, 0},   // TSS 198 s, counters 0 (MEASURED); 4D/4E not supported
    15.0f, 85.0f,   // EVAP monitor fuel window
};

}  // namespace obdsim
