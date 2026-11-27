// pid_codec.h - engineering units -> SAE J1979 raw PID bytes, one place only.
#pragma once
#include "obdsim.h"

namespace obdsim {

struct PidCtx {
  const Profile* p;
  const ModuleDef* m;
  const LiveState* s;
  uint8_t pid01[4];     // already-built monitor status bytes for this module
  uint16_t ffDtc;       // Mode 02 PID 02 only
};

// Writes the data bytes (no 41/PID header) for one PID. Returns the byte
// count, or -1 if this codec has no encoder for the PID. Bitmap PIDs
// (00, 20, 40 ...) are built by the server, not here.
int encodePid(uint8_t pid, const PidCtx& c, uint8_t* out);

// Raw helpers, exposed for the host tests.
uint8_t pctToByte(float pct);                 // A*100/255
uint8_t tempToByte(float c);                  // A-40
uint8_t trimToByte(float pct);                // (A-128)*100/128

}  // namespace obdsim
