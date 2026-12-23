// model.cpp - the live-data model: one LiveState, every PID derived from the
// same few inputs so the numbers stay linked the way a real engine links them.
//
// Anchors: at warm idle with the pedal released, every PID equals the
// profile's MEASURED idle capture. Everything off-idle (how far MAF rises with
// pedal, the cold fast-idle bump, how fast the cat heats) is INFERRED shape,
// tuned to look right on a scan-tool graph, not to match a dyno.
//
// Signal chain for a gas engine, the order a tech should reason in:
//   pedal -> throttle (TP abs/rel/B, TAC cmd) -> airflow (MAF, MAP)
//   -> load (calculated from airflow vs. RPM) -> timing pulls back with load
//   -> fuel control: ECT decides open/closed loop, O2 switching drives STFT.
#include <math.h>

#include "simulator.h"

namespace obdsim {

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float lag(float cur, float target, float tau, float dt) {
  if (tau <= 0) return target;
  float a = dt / (tau + dt);
  return cur + (target - cur) * a;
}

static void stepGas(LiveState& s, ModelCtx& m, const Profile& p, const ModelIn& in, float dt) {
  const Calibration& c = p.cal;
  const float a = clampf(in.app / 100.0f, 0, 1);
  s.baroKpa = c.baro;
  s.timingRawMax = false;

  if (!in.running) {
    // ---- KOEO (or cranking) --------------------------------------------
    // MEASURED for the Versa: MAF reads 0.66 g/s (sensor offset), throttle
    // sits on its default stop, timing reports raw FF, lambda reads lean.
    m.rpmF = in.cranking ? 220.0f : 0.0f;  // cranking speed INFERRED
    s.rpm = m.rpmF;
    s.loadPct = 0; s.absLoadPct = 0;
    s.mafGs = in.mafIatFault ? 0 : c.koeoMaf;
    s.mapKpa = c.baro;
    s.timingRawMax = c.koeoTimingMax;
    s.timingDeg = 0;
    float tp = c.koeoTpAbs + (88.0f - c.koeoTpAbs) * a;   // pedal opens the blade KOEO (drive-by-wire does)
    s.tpAbsPct = tp;
    s.tpRelPct = c.koeoTpRel + (tp - c.koeoTpAbs);
    s.tpBPct = tp + c.tpBOffset;
    s.tacCmdPct = c.koeoTac + (tp - c.koeoTpAbs);
    s.fuelSys1 = 0; s.fuelSys2 = 0;   // not running: no fuel system state
    s.stft[0] = s.stft[1] = 0;
    // Learned trims are stored, not live: a lean truck shows its big
    // LTFT numbers KOEO too, before it ever starts.
    // Vacuum leak: a fixed-size leak is a huge fraction of idle airflow
    // and a rounding error at wide-open throttle, so the lean trims are
    // dramatic at low pedal and trend normal as APP rises.
    float leak = in.leanFault ? powf(1.0f - a, 1.5f) : 0.0f;
    s.ltft[0] = c.ltft[0] + 23.0f * leak;
    s.ltft[1] = c.ltft[1] + 24.0f * leak;
    s.lambdaWb = c.koeoLambda;
    s.wbVolt = 2.2376f + 1.63f * (c.koeoLambda - 0.999f);
    for (int i = 0; i < 4; i++) { s.o2v[i] = c.koeoO2[i]; s.o2trimUsed[i] = false; }
    s.eqCmd = 1.0f;
    s.purgePct = 0; s.evapPa = 0;
    s.railKpa = c.fuelPressKpa;   // KOEO the high side bleeds to the lift pump pressure
    s.fuelPressKpa = c.fuelPressKpa;
    float catTarget = in.ambient;
    s.catC[0] = c.catFixed ? c.catFixedC : lag(s.catC[0], catTarget, 120, dt);
    s.catC[1] = c.catFixed ? c.catFixedC : lag(s.catC[1], catTarget, 120, dt);
  } else {
    // ---- running ---------------------------------------------------------
    float ect = in.ectFault ? -40.0f : in.ectEngine;
    float coldAdd = c.coldIdleAddRpm * clampf((60.0f - ect) / 60.0f, 0, 1);
    float target;
    if (in.vss > 2 && p.vssDrivesRpm) target = 1100.0f + in.vss * 14.0f + a * 1800.0f;  // in gear, INFERRED
    else target = c.idleRpm + coldAdd + a * (c.maxNoLoadRpm - c.idleRpm);
    // Impending idle stall: rpm sags and hunts below idle, the way a
    // lean engine rolls before it dies. The LEDs flicker with it.
    if (in.stallWarn) target = c.idleRpm * (0.74f + 0.16f * sinf(m.phase * 2.0f));
    target = clampf(target, c.idleRpm * 0.9f, 6200);
    m.rpmF = (m.rpmF < 300) ? target : lag(m.rpmF, target, 0.35f, dt);
    s.rpm = m.rpmF;

    const float rr = s.rpm / c.idleRpm;
    s.tpAbsPct = c.idleTpAbs + (88.0f - c.idleTpAbs) * a;
    s.tpRelPct = s.tpAbsPct - (c.idleTpAbs - c.idleTpRel);
    s.tpBPct = s.tpAbsPct + c.tpBOffset;
    s.tacCmdPct = s.tpAbsPct - (c.idleTpAbs - c.idleTac);
    // MAP rises toward baro as the blade opens (manifold fills).
    s.mapKpa = c.idleMap + (c.baro - 3.0f - c.idleMap) * powf(a, 0.6f) + (in.vss > 2 ? 8.0f : 0);
    // Boost (PID 70): a healthy turbo truck makes boost with pedal;
    // the lean/underboost fault caps actual boost near baro while the
    // command keeps climbing, which is the P0299 story in live data.
    s.boostCmdKpa = c.baro + 130.0f * a;
    s.boostActKpa = in.boostFault ? c.baro + 18.0f * a : s.boostCmdKpa - 4.0f * a;
    if (in.boostFault) {
      float cap = c.baro + 15.0f * a;
      if (s.mapKpa > cap) s.mapKpa = cap;
    } else if (a > 0.25f) {
      s.mapKpa += (s.boostActKpa - c.baro) * 0.8f;  // manifold fills past baro under boost
    }
    // MAF ~ rpm x manifold density (speed-density, the same physics the ECM uses).
    float maf = c.idleMaf * rr * (s.mapKpa / c.idleMap);
    s.mafGs = in.mafIatFault ? 0 : maf;
    // Calculated load is airflow per intake stroke vs. peak; at idle = MEASURED idle load.
    s.loadPct = clampf(c.idleLoad * (s.mapKpa / c.idleMap), 0, 100);
    s.absLoadPct = clampf(c.idleAbsLoad * (s.mapKpa / c.idleMap), 0, 100);
    // Timing: advance with rpm, retard with load (INFERRED shape).
    float x = clampf((s.rpm - c.idleRpm) / 3000.0f, 0, 1);
    s.timingDeg = c.idleTiming + 24.0f * x - 10.0f * a * a;

    // Fuel control loop status (PID 03).
    uint8_t fs;
    if (in.ectFault) fs = 8;                       // OL due to system fault
    else if (in.mafIatFault) fs = 8;
    else if (ect < c.closedLoopEctC) fs = 1;      // OL, not warm enough
    else if (a > 0.9f) fs = 4;                     // OL, power enrichment
    else fs = 2;                                   // closed loop
    s.fuelSys1 = fs;
    s.fuelSys2 = (p.pid13 & 0xF0) ? fs : 0;        // second bank only on a V engine
    const bool cl = (fs == 2);

    // O2 switching. Closed loop: 1 Hz at idle, faster with flow. The front
    // sensor crosses 0.45 V each half cycle; STFT ramps opposite.
    float f = 1.0f + a + in.vss / 120.0f;   // ~1 Hz idle, capped at 2 Hz: faster aliases on a
    if (f > 2.0f) f = 2.0f;                  // tool that refreshes each PID only 2-5 times a second
    m.phase += 6.2831853f * f * dt;
    if (m.phase > 6.2831853f) m.phase -= 6.2831853f;
    float sw = tanhf(3.0f * sinf(m.phase));
    float sw2 = tanhf(3.0f * sinf(m.phase + 1.3f));
    if (cl) {
      if (in.leanFault) {
        // Lean both banks from a vacuum leak: worst at idle, fading as
        // the pedal opens and the leak becomes a small share of total
        // airflow. Front O2s biased low and lambda lean in proportion,
        // STFT stacked on an already-maxed LTFT at low APP is the tell.
        float leak = powf(1.0f - a, 1.5f);
        s.o2v[0] = 0.45f - 0.25f * leak + (0.38f - 0.27f * leak) * sw;
        s.o2v[2] = 0.45f - 0.27f * leak + (0.38f - 0.27f * leak) * sw2;
        s.stft[0] = c.stft[0] + 17.0f * leak - 2.3f * sw;
        s.stft[1] = c.stft[1] + 18.0f * leak - 2.3f * sw2;
        s.lambdaWb = 1.0f + 0.13f * leak + 0.03f * sinf(m.phase);
      } else {
        s.o2v[0] = 0.45f + 0.38f * sw;
        s.o2v[2] = 0.45f + 0.38f * sw2;
        s.stft[0] = c.stft[0] - 2.3f * sw;
        s.stft[1] = c.stft[1] - 2.3f * sw2;
        s.lambdaWb = 1.0f + 0.025f * sinf(m.phase);  // swing for pump-current graph
      }
      s.eqCmd = c.eqCmd;
    } else {
      float v = (fs == 4) ? 0.86f : 0.45f;        // OL: rich at WOT, bias voltage when cold
      s.o2v[0] = v; s.o2v[2] = v;
      s.stft[0] = s.stft[1] = 0;
      s.lambdaWb = (fs == 4) ? 0.88f : 1.0f;
      s.eqCmd = (fs == 1) ? c.eqCold : (fs == 4 ? 0.88f : 1.0f);
    }
    // Rear O2: healthy cat holds it steady; a worn cat (Raptor,
    // lean-cooked, Greg Dec 23, 2026) lets it switch in sympathy
    // with the front, delayed and attenuated by catSwitchRatio.
    // Damage is permanent: repairing the lean fault does not heal it.
    if (cl && c.catSwitchRatio > 0.1f) {
      s.o2v[1] = 0.45f + 0.38f * c.catSwitchRatio * tanhf(3.0f * sinf(m.phase - 1.1f));
      s.o2v[3] = 0.45f + 0.38f * c.catSwitchRatio * tanhf(3.0f * sinf(m.phase + 0.2f));
    } else if (cl) {
      static float slowPhase = 0.0f;
      slowPhase += 6.2831853f * (f / 13.0f) * dt;
      if (slowPhase > 6.2831853f) slowPhase -= 6.2831853f;
      s.o2v[1] = 0.45f + 0.28f * tanhf(8.0f * sinf(slowPhase - 1.1f));
      s.o2v[3] = 0.45f + 0.28f * tanhf(8.0f * sinf(slowPhase + 0.2f));
    } else {
      s.o2v[1] = c.o2Rear[0];
      s.o2v[3] = c.o2Rear[1];
    }

    for (int i = 0; i < 4; i++) s.o2trimUsed[i] = false;
    if (c.o2TrimFront) {
      s.o2trimUsed[0] = s.o2trimUsed[2] = true;
      s.o2trim[0] = c.frontTrimPct[0]; s.o2trim[2] = c.frontTrimPct[1];
    }
    s.wbVolt = 2.2376f + 1.63f * (s.lambdaWb - 0.999f);
    float leakLt = in.leanFault ? powf(1.0f - a, 1.5f) : 0.0f;
    s.ltft[0] = in.kamLost ? 0 : c.ltft[0] + 23.0f * leakLt;
    s.ltft[1] = in.kamLost ? 0 : c.ltft[1] + 24.0f * leakLt;

    // EVAP purge only runs warm and in closed loop.
    s.purgePct = (cl && !in.purgeFault) ? c.purgeWarmPct * (1.0f + 0.5f * a) : 0;
    s.evapPa = (s.purgePct > 0) ? c.evapWarmPa : 0;
    s.fuelPressKpa = c.fuelPressKpa;
    s.railKpa = c.railIdleKpa + 9000.0f * a;
    float catTarget = c.catIdleC + 280.0f * a + in.vss * 1.5f;
    s.catC[0] = c.catFixed ? c.catFixedC : lag(s.catC[0], catTarget, 40, dt);
    s.catC[1] = c.catFixed ? c.catFixedC : lag(s.catC[1], catTarget - 5.0f * a, 40, dt);
  }
  // Low-side fuel pressure sensor circuit high (P018D): voltage tracks
  // pressure on this sensor, and an open ground / short to reference
  // pulls the signal to the top of its range, so PID 0A reads at the
  // sensor limit, 743 kPa on GM's 0-743 kPa scaling, in both the ECM
  // and the FPCM that actually reads the sensor. Rail pressure (PID
  // 23) is a different sensor and stays plausible, which is the tell.
  if (in.fuelPressHigh) s.fuelPressKpa = 743.0f;
  s.iatC = in.mafIatFault ? -40.0f : c.iatC;
  s.iat2C = c.iatC + c.iat2Offset;
  s.ethanolPct = c.ethanolPct;
  s.appDPct = c.appDRest + (c.appDMax - c.appDRest) * a;
  s.appEPct = c.appERest + (c.appEMax - c.appERest) * a;
}

static void stepDiesel(LiveState& s, ModelCtx& m, const Profile& p, const ModelIn& in, float dt) {
  const Calibration& c = p.cal;
  const DieselCal& d = *p.diesel;
  const float a = clampf(in.app / 100.0f, 0, 1);
  const float ect = in.ectFault ? -40.0f : in.ectEngine;
  s.baroKpa = c.baro;
  s.appDPct = c.appDRest + (c.appDMax - c.appDRest) * a;
  s.appEPct = c.appERest + (c.appEMax - c.appERest) * a;
  s.reagentPct = d.reagentPct;
  s.regenTriggerPct = in.sootPct;
  s.sootPct = in.sootPct;
  s.regenActive = in.regenActive;
  s.railTempC = d.railTemp;
  s.oilC = in.ectEngine + d.oilOffsetC;
  s.fuelSys1 = s.fuelSys2 = 0;   // diesels report no PID 03

  // Glow-plug lamp: on at key-on when cold. MEASURED: ~6 s at 51 F (10.6 C).
  // Scaling with temperature is INFERRED (linear to zero at 40 C).
  if (!in.running && in.keyOnSec < 0.05f) {
    float secs = d.glowSecAt10C * clampf((40.0f - in.ectEngine) / (40.0f - 10.6f), 0, 1.8f);
    m.glowSec = secs;
  }
  if (m.glowSec > 0 && !in.running) m.glowSec -= dt;
  s.glowLamp = in.keyOn && !in.running && m.glowSec > 0;

  if (!in.running) {
    // KOEO cold soak (INFERRED): temps relax to coolant, lift pump primes
    // to 406 kPa in about 2 s, rail sits at lift-pump pressure.
    m.rpmF = in.cranking ? 180.0f : 0.0f;
    s.rpm = m.rpmF;
    s.loadPct = 0; s.fuelRateLph = 0; s.torqueDemandPct = 0; s.torqueActualPct = 0;
    s.injTimingDeg = 0;
    float soak = in.ectEngine;
    for (int i = 0; i < 3; i++) s.iatSensC[i] = lag(s.iatSensC[i], soak, 30, dt);
    for (int i = 0; i < 2; i++) { s.cacC[i] = lag(s.cacC[i], soak, 30, dt); s.egrTempC[i] = lag(s.egrTempC[i], soak, 60, dt); }
    for (int i = 0; i < 4; i++) s.egtC[i] = lag(s.egtC[i], soak, 60, dt);
    s.iatC = s.iatSensC[0];
    s.fuelPressKpa = d.liftPumpKpa * clampf(in.keyOnSec / 2.0f, 0, 1);
    s.railCmdKpa = 0; s.railActKpa = d.koeoRailKpa; s.railBKpa = d.koeoRailKpa;
    s.boostCmdKpa = c.baro; s.boostActKpa = c.baro; s.mapKpa = c.baro;
    // KOEO correlation: MAP, BARO, boost and EBP all read atmosphere.
    // The P0471 fault skews EBP +15 kPa so the sanity check fails
    // before cranking (Greg, Dec 19, 2026 - the old International
    // 7.3L performance diag sheet test).
    s.ebpKpa = c.baro + (in.ebpSkew ? 15.0f : 0.0f);
    s.vgtCmdPct = d.koeoVgt; s.vgtActPct = d.koeoVgt;
    s.egrCmdPct = 0; s.egrActPct = 0;
    s.noxPpm[0] = s.noxPpm[1] = 0;
    s.dpfDeltaKpa = 0;
    s.iafCmdPct = d.iafCmd; s.iafPosPct = d.iafCmd;
    return;
  }
  float coldAdd = c.coldIdleAddRpm * clampf((60.0f - ect) / 60.0f, 0, 1);
  float target = (in.vss > 2) ? 900.0f + in.vss * 10.0f + a * 900.0f
                              : c.idleRpm + coldAdd + a * (c.maxNoLoadRpm - c.idleRpm);
  if (in.regenActive) target = 1500.0f;   // service regen holds 1500 rpm
  target = clampf(target, c.idleRpm * 0.9f, 3300);
  m.rpmF = (m.rpmF < 300) ? target : lag(m.rpmF, target, 0.4f, dt);
  s.rpm = m.rpmF;
  const float rr = s.rpm / c.idleRpm;
  const float x = clampf((s.rpm - c.idleRpm) / 2400.0f, 0, 1);
  s.loadPct = clampf(c.idleLoad + 80.0f * a + in.vss * 0.1f, 0, 100);
  s.fuelRateLph = d.fuelRateIdle * rr * (1.0f + 7.0f * a);
  s.torqueDemandPct = d.torqueDemandIdle + 88.0f * a;
  s.torqueActualPct = d.torqueActualIdle + 80.0f * a;
  s.injTimingDeg = d.injTimingIdle + 9.0f * x;
  s.railActKpa = d.railActIdle + 120000.0f * a + 20000.0f * x;
  s.railCmdKpa = d.railCmdIdle + 120000.0f * a + 20000.0f * x;
  s.railBKpa = d.railBIdle + 110000.0f * a + 18000.0f * x;
  s.boostActKpa = d.boostActIdle + 160.0f * a * x + 20.0f * a;
  s.boostCmdKpa = d.boostCmdIdle + 160.0f * a * x + 20.0f * a;
  s.mapKpa = d.mapIdle + (s.boostActKpa - d.boostActIdle);
  // Exhaust manifold pressure runs above boost under load; the
  // +15 kPa sensor skew rides on top at every operating point.
  s.ebpKpa = s.mapKpa + 18.0f + 90.0f * a * x + (in.ebpSkew ? 15.0f : 0.0f);
  s.vgtCmdPct = d.vgtCmdIdle + 20.0f * a;
  s.vgtActPct = d.vgtActIdle + 20.0f * a;
  s.egrCmdPct = d.egrIdle * (1.0f - a);
  s.egrActPct = s.egrCmdPct;
  s.iafCmdPct = d.iafCmd;
  s.iafPosPct = d.iafPos + (100.0f - d.iafPos) * a;
  s.fuelPressKpa = d.liftPumpKpa;
  for (int i = 0; i < 3; i++) s.iatSensC[i] = lag(s.iatSensC[i], d.iatSens[i] + 20.0f * a, 20, dt);
  for (int i = 0; i < 2; i++) {
    s.cacC[i] = lag(s.cacC[i], d.cac[i] + 15.0f * a, 20, dt);
    s.egrTempC[i] = lag(s.egrTempC[i], d.egrTemp[i] + 150.0f * a, 30, dt);
  }
  for (int i = 0; i < 4; i++) s.egtC[i] = lag(s.egtC[i], d.egt[i] + 380.0f * a, 25, dt);
  s.iatC = in.mafIatFault ? -40.0f : s.iatSensC[0];
  s.noxPpm[0] = d.noxIdle[0] + 350.0f * a;
  s.noxPpm[1] = d.noxIdle[1] + 25.0f * a;
  // DPF delta pressure scales with soot load: high near the regen
  // trigger, low but above zero after a service regen.
  // During regen the pedal is released but exhaust flow is that of
  // ~40% APP at 1500 rpm, so delta starts at that reading and ramps
  // down as soot burns off (Greg, Dec 23, 2026).
  float flowA = in.regenActive ? 0.4f : a;
  s.dpfDeltaKpa = (d.dpfDeltaIdle + 7.0f * flowA * x) * (0.5f + in.sootPct / 25.0f);
  if (in.regenActive) {
    // Exhaust temps climb toward regen territory (~600 C at the DPF).
    for (int i = 0; i < 4; i++) s.egtC[i] = lag(s.egtC[i], 420.0f + 60.0f * i, 20, dt);
  }
  s.reagentRateLph = d.reagentRate * (1.0f + 6.0f * a);
}

void stepModel(LiveState& s, ModelCtx& m, const Profile& p, const ModelIn& in, float dt) {
  s.keyOn = in.keyOn;
  s.running = in.running;
  s.appPct = in.app;
  s.vssKph = in.running ? in.vss : 0;
  s.ectC = in.ectFault ? -40.0f : in.ectEngine;
  s.fuelLevelPct = in.fuel;
  s.ambientC = in.ambient;
  if (p.diesel) stepDiesel(s, m, p, in, dt);
  else stepGas(s, m, p, in, dt);

  // Module voltage: charging when running, battery when KOEO, sags while
  // cranking and while the glow plugs pull ~100 A (Sierra MEASURED 11.6 V).
  const ModuleDef& ecm = p.modules[0];
  float v = in.running ? ecm.voltRun : ecm.voltKoeo;
  if (in.cranking) v = 10.2f;
  else if (s.glowLamp) v = 11.6f;
  s.moduleV = v;
  if (!in.keyOn) {
    s.rpm = 0;
    s.glowLamp = false;
  }
}

}  // namespace obdsim
