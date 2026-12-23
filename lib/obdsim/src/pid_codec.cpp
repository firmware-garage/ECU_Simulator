// pid_codec.cpp - every Mode 01/02 PID scaling lives here.
//
// Formulas are SAE J1979 / J1979-DA. Each case notes the formula the scan
// tool applies, so you can check a raw byte against the Autel by hand:
// e.g. ECT raw 0x5A -> 90 - 40 = 50 C.
// Rounding is to nearest, so a measured display value re-encodes to the
// same raw byte the car sent (checked in test/host for the captured values).
#include "pid_codec.h"

#include <math.h>
#include <string.h>

namespace obdsim {

static inline long rnd(float v) { return lroundf(v); }
static inline uint8_t clampU8(long v) { return v < 0 ? 0 : (v > 255 ? 255 : (uint8_t)v); }
static inline uint16_t clampU16(long v) { return v < 0 ? 0 : (v > 65535 ? 65535 : (uint16_t)v); }
static inline void put16(uint8_t* o, uint16_t v) { o[0] = v >> 8; o[1] = v & 0xFF; }
static inline void put32(uint8_t* o, uint32_t v) {
  o[0] = v >> 24; o[1] = (v >> 16) & 0xFF; o[2] = (v >> 8) & 0xFF; o[3] = v & 0xFF;
}

uint8_t pctToByte(float pct) { return clampU8(rnd(pct * 255.0f / 100.0f)); }
uint8_t tempToByte(float c) { return clampU8(rnd(c) + 40); }
uint8_t trimToByte(float pct) { return clampU8(rnd(pct * 128.0f / 100.0f) + 128); }
static uint16_t temp16(float c) { return clampU16(rnd((c + 40.0f) * 10.0f)); }  // 0.1 C, -40
static uint16_t kpa10(float kpa) { return clampU16(rnd(kpa / 10.0f)); }          // 10 kPa/bit
static uint16_t boost16(float kpa) { return clampU16(rnd(kpa / 0.03125f)); }    // 0.03125 kPa/bit

// Module view: the TCM sees the same engine a little differently (its own
// A/D, its own sample time). Offsets are per module in the profile.
static float modRpm(const PidCtx& c) {
  // Cranking rpm is real rpm: the model turns the engine at 220 (gas)
  // or 180 (diesel) during crank and the LCD shows it, so PID 0C must
  // serve it too. Gating on running served 0 until the engine caught,
  // which hid the Versa P0340 long crank from the scan tool entirely
  // (Greg, Dec 20, 2026). The per-module offset is a running-engine
  // sampling difference, so it does not apply while cranking.
  if (c.s->rpm <= 0) return 0;
  return c.s->rpm + (c.s->running ? c.m->rpmOffset : 0.0f);
}
static float modEct(const PidCtx& c) {
  // A sensor fault reads the same in every module that shares the signal.
  if (c.s->ectC <= -39.5f) return -40;
  return c.s->ectC + c.m->ectOffsetC;
}
static float modVolt(const PidCtx& c) {
  const ModuleDef& m0 = c.p->modules[0];
  float d = c.s->running ? (c.m->voltRun - m0.voltRun) : (c.m->voltKoeo - m0.voltKoeo);
  return c.s->moduleV + d;
}

int encodePid(uint8_t pid, const PidCtx& c, uint8_t* o) {
  const LiveState& s = *c.s;
  const Profile& p = *c.p;
  // A ModuleDef may carry a fixed raw payload (diesel AECD timers etc.)
  for (uint8_t i = 0; i < c.m->nRaw; i++) {
    if (c.m->raw[i].pid == pid) {
      memcpy(o, c.m->raw[i].data, c.m->raw[i].len);
      return c.m->raw[i].len;
    }
  }
  switch (pid) {
    case 0x01:  // monitor status since DTCs cleared: A MIL+count, B/C/D monitors
      memcpy(o, c.pid01, 4);
      return 4;
    case 0x02:  // Mode 02 only: DTC that stored the freeze frame
      put16(o, c.ffDtc);
      return 2;
    case 0x03:  // fuel system status: 1 OL temp, 2 CL, 4 OL load, 8 OL fault
      o[0] = s.fuelSys1;
      o[1] = s.fuelSys2;
      return 2;
    case 0x04: o[0] = pctToByte(s.loadPct); return 1;          // A*100/255 %
    case 0x05: o[0] = tempToByte(modEct(c)); return 1;         // A-40 C
    case 0x06: o[0] = trimToByte(s.stft[0]); return 1;         // (A-128)*100/128 %
    case 0x07: o[0] = trimToByte(s.ltft[0]); return 1;
    case 0x08: o[0] = trimToByte(s.stft[1]); return 1;
    case 0x09: o[0] = trimToByte(s.ltft[1]); return 1;
    case 0x0A: o[0] = clampU8(rnd(s.fuelPressKpa / 3.0f)); return 1;  // 3*A kPa gauge
    case 0x0B: {  // MAP: A kPa, or A*(PID4F D*10)/255 when 4F scales it
      float maxKpa = p.pid4F[3] ? p.pid4F[3] * 10.0f : 255.0f;
      o[0] = clampU8(rnd(s.mapKpa * 255.0f / maxKpa));
      return 1;
    }
    case 0x0C: put16(o, clampU16(rnd(modRpm(c) * 4.0f))); return 2;  // (256A+B)/4 rpm
    case 0x0D: o[0] = clampU8(rnd(s.vssKph)); return 1;               // km/h
    case 0x0E:  // timing advance A/2-64 deg; Versa KOEO sends FF (MEASURED)
      o[0] = s.timingRawMax ? 0xFF : clampU8(rnd((s.timingDeg + 64.0f) * 2.0f));
      return 1;
    case 0x0F: o[0] = tempToByte(s.iatC); return 1;
    case 0x10: put16(o, clampU16(rnd(s.mafGs * 100.0f))); return 2;  // (256A+B)/100 g/s
    case 0x11: o[0] = pctToByte(s.tpAbsPct); return 1;
    case 0x13: o[0] = p.pid13; return 1;
    case 0x14: case 0x15: case 0x18: case 0x19: {  // narrowband: A/200 V, B trim or FF
      int idx = (pid == 0x14) ? 0 : (pid == 0x15) ? 1 : (pid == 0x18) ? 2 : 3;
      o[0] = clampU8(rnd(s.o2v[idx] * 200.0f));
      o[1] = s.o2trimUsed[idx] ? trimToByte(s.o2trim[idx]) : 0xFF;
      return 2;
    }
    case 0x1C: o[0] = c.m->pid1C ? c.m->pid1C : p.pid1C; return 1;
    case 0x1E: o[0] = 0x00; return 1;  // aux input: bit0 PTO active
    case 0x1F: {  // run time since start, s
      long t = (long)s.timeSinceStartS + c.m->tssOffsetS;
      put16(o, clampU16(t));
      return 2;
    }
    case 0x21: put16(o, clampU16(rnd(s.distMilKm))); return 2;
    case 0x23: put16(o, kpa10(s.railKpa)); return 2;  // fuel rail gauge, 10 kPa/bit
    case 0x24: case 0x28: {  // wide-range O2 B1S1 / B2S1: AB equiv ratio, CD volts
      float lam = (pid == 0x28) ? s.lambdaWb * 1.005f : s.lambdaWb;  // banks a hair apart
      put16(o, clampU16(rnd(lam * 32768.0f)));
      put16(o + 2, clampU16(rnd(s.wbVolt * 8192.0f)));
      return 4;
    }
    case 0x34: case 0x38: {  // wide-range O2 B1S1/B2S1: AB equiv ratio, CD pump current mA
      float lam = (pid == 0x38) ? s.lambdaWb * 1.005f : s.lambdaWb;
      put16(o, clampU16(rnd(lam * 32768.0f)));
      float ma = (lam - 1.0f) * 30.0f;   // LSU pump current, ~30 mA per lambda unit
      put16(o + 2, clampU16(rnd((ma + 128.0f) * 256.0f)));
      return 4;
    }
    case 0x2E: o[0] = pctToByte(s.purgePct); return 1;
    case 0x2F: o[0] = pctToByte(s.fuelLevelPct); return 1;
    case 0x30: o[0] = s.warmups; return 1;
    case 0x31: put16(o, clampU16(rnd(s.distClearKm))); return 2;
    case 0x32: {  // evap vapor pressure, signed, 0.25 Pa/bit
      int16_t v = (int16_t)rnd(s.evapPa * 4.0f);
      put16(o, (uint16_t)v);
      return 2;
    }
    case 0x33: o[0] = clampU8(rnd(s.baroKpa)); return 1;
    case 0x3C: put16(o, temp16(s.catC[0])); return 2;  // (256A+B)/10-40 C
    case 0x3D: put16(o, temp16(s.catC[1])); return 2;  // bank 2 sensor 1 (Impala)
    case 0x3E: put16(o, temp16(s.catC[0] - 15.0f)); return 2;  // bank 1 sensor 2, cooler downstream
    case 0x3F: put16(o, temp16(s.catC[1] - 15.0f)); return 2;  // bank 2 sensor 2
    case 0x42: put16(o, clampU16(rnd(modVolt(c) * 1000.0f))); return 2;  // mV
    case 0x43: put16(o, clampU16(rnd(s.absLoadPct * 255.0f / 100.0f))); return 2;
    case 0x44: put16(o, clampU16(rnd(s.eqCmd * 32768.0f))); return 2;
    case 0x45: o[0] = pctToByte(s.tpRelPct); return 1;
    case 0x46: o[0] = tempToByte(s.ambientC); return 1;
    case 0x47: o[0] = pctToByte(s.tpBPct); return 1;
    case 0x49: o[0] = pctToByte(s.appDPct); return 1;
    case 0x4A: o[0] = pctToByte(s.appEPct); return 1;
    case 0x4C: o[0] = pctToByte(s.tacCmdPct); return 1;
    case 0x4D: put16(o, clampU16(rnd(s.minMil))); return 2;
    case 0x4E: put16(o, clampU16(rnd(s.minClear))); return 2;
    case 0x4F: memcpy(o, p.pid4F, 4); return 4;
    case 0x51: o[0] = (uint8_t)p.fuel; return 1;
    case 0x52: o[0] = pctToByte(s.ethanolPct); return 1;
    case 0x5C: o[0] = tempToByte(s.oilC); return 1;
    case 0x5D: put16(o, clampU16(rnd((s.injTimingDeg + 210.0f) * 128.0f))); return 2;
    case 0x5E: put16(o, clampU16(rnd(s.fuelRateLph * 20.0f))); return 2;  // 0.05 L/h
    case 0x61: o[0] = clampU8(rnd(s.torqueDemandPct) + 125); return 1;   // A-125 %
    case 0x62: o[0] = clampU8(rnd(s.torqueActualPct) + 125); return 1;
    case 0x63: return -1;  // reference torque is a fixed value: profile supplies it raw
    case 0x65:  // aux I/O: A supported (bit3 glow lamp), B status
      o[0] = 0x08;
      o[1] = s.glowLamp ? 0x08 : 0x00;
      return 2;
    case 0x68:  // IAT sensors: A support, then B1S1 B1S2 B1S3 B2S1 B2S2 B2S3 (A-40)
      if (p.fuel == FuelType::Diesel) {
        o[0] = 0x07;
        o[1] = tempToByte(s.iatSensC[0]); o[2] = tempToByte(s.iatSensC[1]); o[3] = tempToByte(s.iatSensC[2]);
      } else {  // Impala: only B1S2 (the IAT2 in the intake) is reported (MEASURED)
        o[0] = 0x02;
        o[1] = 0; o[2] = tempToByte(s.iat2C); o[3] = 0;
      }
      o[4] = o[5] = o[6] = 0;
      return 7;
    case 0x69:  // EGR: A support, B cmd A, C actual A, D error A
      o[0] = 0x07;
      o[1] = pctToByte(s.egrCmdPct);
      o[2] = pctToByte(s.egrActPct);
      o[3] = trimToByte(s.egrCmdPct > 0.5f ? (s.egrActPct - s.egrCmdPct) * 100.0f / s.egrCmdPct : 0);
      o[4] = o[5] = o[6] = 0;
      return 7;
    case 0x6A:  // intake air flow control: A support, B cmd A, C rel pos A
      o[0] = 0x03;
      o[1] = pctToByte(s.iafCmdPct);
      o[2] = pctToByte(s.iafPosPct);
      o[3] = o[4] = 0;
      return 5;
    case 0x6B:  // EGR temp: A support, B..E (A-40)
      o[0] = 0x03;
      o[1] = tempToByte(s.egrTempC[0]);
      o[2] = tempToByte(s.egrTempC[1]);
      o[3] = o[4] = 0;
      return 5;
    case 0x6D:  // fuel pressure control: A support, BC cmd A, DE actual A, F temp A, GH cmd B, IJ act B, K temp B
      o[0] = 0x17;  // cmd A, actual A, temp A, actual B
      put16(o + 1, kpa10(s.railCmdKpa));
      put16(o + 3, kpa10(s.railActKpa));
      o[5] = tempToByte(s.railTempC);
      put16(o + 6, 0);
      put16(o + 8, kpa10(s.railBKpa));
      o[10] = 0;
      return 11;
    case 0x6F:  // turbo compressor inlet pressure: A support, BC inlet A, DE inlet B (0.03125 kPa/bit)
      o[0] = 0x01;
      put16(o + 1, boost16(s.baroKpa - 2.0f));  // slight inlet depression, INFERRED
      put16(o + 3, 0);
      return 5;
    case 0x70:  // boost: A support, BC cmd A, DE act A, FG cmd B, HI act B, J status
      o[0] = 0x03;
      put16(o + 1, boost16(s.boostCmdKpa));
      put16(o + 3, boost16(s.boostActKpa));
      put16(o + 5, 0); put16(o + 7, 0);
      o[9] = 0;
      return 10;
    case 0x73:  // exhaust pressure: A support, BC sensor 1, DE sensor 2 (0.01 kPa/bit)
      o[0] = 0x01;
      put16(o + 1, clampU16(rnd(s.ebpKpa * 100.0f)));
      put16(o + 3, 0);
      return 5;
    case 0x71:  // VGT: A support, B cmd A, C act A, D cmd B, E act B, F status
      o[0] = 0x03;
      o[1] = pctToByte(s.vgtCmdPct);
      o[2] = pctToByte(s.vgtActPct);
      o[3] = o[4] = o[5] = 0;
      return 6;
    case 0x77:  // charge air cooler temp: A support, B..E
      o[0] = 0x03;
      o[1] = tempToByte(s.cacC[0]);
      o[2] = tempToByte(s.cacC[1]);
      o[3] = o[4] = 0;
      return 5;
    case 0x78:  // EGT bank 1: A support, 4 x 16-bit 0.1 C -40
      o[0] = 0x0F;
      for (int i = 0; i < 4; i++) put16(o + 1 + 2 * i, temp16(s.egtC[i]));
      return 9;
    case 0x7A:  // DPF bank 1: A support, BC delta P (signed 0.01 kPa), DE inlet, FG outlet
      o[0] = 0x01;
      put16(o + 1, (uint16_t)(int16_t)rnd(s.dpfDeltaKpa * 100.0f));
      put16(o + 3, 0); put16(o + 5, 0);
      return 7;
    case 0x7F:  // engine run time: A support, B-E total s, F-I idle s, J-M PTO s
      o[0] = 0x03;
      put32(o + 1, s.engineRunS);
      put32(o + 5, s.idleRunS);
      put32(o + 9, 0);
      return 13;
    case 0x83:  // NOx sensor: A support, BC B1S1 ppm, DE B1S2 ...
      o[0] = 0x03;
      put16(o + 1, clampU16(rnd(s.noxPpm[0])));
      put16(o + 3, clampU16(rnd(s.noxPpm[1])));
      put16(o + 5, 0); put16(o + 7, 0);
      return 9;
    case 0x85:  // NOx control: BC avg reagent 0.005 L/h, DE demanded, F tank %, G-J warn time
      return -1;  // tank level moves with nothing on the bench, so the profile supplies it raw
    case 0x8B: {  // aftertreatment status: A support, B status/type,
                  // C regen trigger %, D-E avg min, F-G avg km (history MEASURED)
      o[0] = 0x7F;
      o[1] = s.regenActive ? 0x03 : 0x02;   // bit0 regen in progress, type active
      o[2] = clampU8(rnd(s.regenTriggerPct * 255.0f / 100.0f));
      put16(o + 3, 708);
      put16(o + 5, 500);
      return 7;
    }
    default:
      return -1;
  }
}

}  // namespace obdsim
