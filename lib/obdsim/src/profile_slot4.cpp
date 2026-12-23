// profile_slot4.cpp - EMPTY fourth vehicle slot. Fill in after the capture.
//
// The slot compiles and is listed on the web page and LCD as "Slot 4 (empty)"
// but cannot be selected until `enabled` is true and a VIN is set. Every
// value below is a neutral placeholder that keeps the build valid.
//
// WHAT TO CAPTURE (Autel MS906 Pro, generic OBD II, engine warm at idle),
// and where each item goes:
//
//  1. Protocol line on the Autel's first screen. This firmware only speaks
//     ISO 15765-4 CAN 500 kbps 11-bit. If it says 29-bit or 250 kbps, stop:
//     that car needs firmware changes, not just a profile.
//  2. Responder list (7E8, 7E9, 7EA, ...). One ModuleDef per responder:
//     respId as seen, reqId = respId - 8.
//  3. VIN: the F-150 candidate's obfuscated VIN is already in place below. For a
//     different truck (the Ram), obfuscate: keep positions 1-8 (WMI + VDS) and 10-11
//     (year, plant), replace 12-17 with 5xxxxx, recompute position 9 with
//     `python3 tools/vin_check.py <VIN>` and paste the result. Never commit the
//     real VIN. test/host fails the build if the check digit is wrong.
//  4. Supported PID list per module (Autel "PID list" or step through 0100,
//     0120, 0140 ... in the raw view). Paste into kEcmPids / kTcmPids. Any PID
//     pid_codec.cpp doesn't encode makes test/host fail and tells you which.
//  5. PID 01 raw bytes per module (e.g. 81 07 E5 A5). Byte B low bits ->
//     monBSupported, byte C -> monCSupported, byte B bits 4-6 -> stockIncB,
//     byte D -> stockIncD. Bit 3 of byte B set = diesel (compression = true).
//  6. Warm idle values for every PID -> the Calibration block. Mark each one
//     MEASURED. Then KOEO values (key on, engine off) -> the koeo* fields.
//  7. PID 1C per module (it differs between modules on the Versa).
//  8. Stored, pending and permanent codes (Mode 03 / 07 / 0A) per module ->
//     kStock, and the freeze frame (Mode 02) -> stockFF().
//  9. Mode 06 (MID list, then each MID's TIDs with unit, value, min, max) -> kM06.
// 10. Mode 09 PID 04 CALID, 06 CVN and 0A ECU name -> the ModuleDef strings.
// 11. Bookkeeping: PID 1F, 21, 30, 31, 4D, 4E -> the Bookkeeping line.
// 12. The odometer and capture date in this header, for the record.
//
// The F-150 noted as the likely fourth vehicle: read its padding byte and
// responder IDs off the capture (PicoScope or the Autel raw view) - don't assume.
#include "obdsim.h"

namespace obdsim {
namespace slot4 {

// TODO(capture): replace with the real supported-PID lists.
static const uint8_t kEcmPids[] = {0x01, 0x04, 0x05, 0x0C, 0x0D, 0x0F, 0x11, 0x1C, 0x1F, 0x42};

static const ModuleDef kModules[] = {
    {"ECM", "EngineControl", 0x7E0, 0x7E8, kEcmPids, sizeof(kEcmPids), nullptr, 0,
     0x07, 0x00,   // TODO(capture): PID 01 byte B / C supported bits
     0x00, 0x00,   // TODO(capture): stock incomplete bits
     0x00, true, "CALID-PLACEHOLDR", 0x00000000,
     0, 0.0f, 14.2f, 12.6f, 0, 0x01, nullptr, 0},
    // TODO(capture): add the TCM (and any others) here, then set nModules below.
};

static const FaultDef kFaults[] = {
    {"P0118", "ECT circuit high, reads -40 C (generic)", 0, {P(0x0118)}, 1, Trigger::Continuous,
     Effect::EctOpenHigh, true, -1, 0, 0xFF, true, PermClear::DriveCycle, false},
};

}  // namespace slot4

extern const Profile kSlot4;
const Profile kSlot4 = {
    "slot4", "Slot 4 (empty - capture pending)", "Slot 4 (empty)",
    "1FTMF1CM1BF500234",   // 2011 F-150 3.7 V6 candidate: already obfuscated, check digit valid
    false,     // TODO(capture): set true once the VIN and PID lists are in
    FuelType::Gasoline, false,
    0x03, 0x01, {0, 0, 0, 0}, 0x00,
    slot4::kModules, 1, slot4::kFaults, 1,
    nullptr, 0, nullptr, 0,
    {
        // TODO(capture): every value here. These are generic placeholders.
        750, 4200, 250, 20, 18, 4.0f, 35, 100, 10,
        12, 4, 0, 12, 0, 100, 0, 100,
        {0, 0}, {0, 0}, 1.0f, 1.05f,
        {0.6f, 0.6f}, 0.0f, false, {0, 0},
        0.5f, 12, 4, 12, 1.0f, {0.45f, 0.45f, 0.45f, 0.45f}, false,
        25, 0, false, 0, 450, 10, -100, 0, 0, 0,
        40, 85, 25, 50, 0, true,
    },
    nullptr, nullptr, 0, 0,
    {0, 0, 0, 0, 0, 0, 0, 0},
    0, 0,
};

}  // namespace obdsim
