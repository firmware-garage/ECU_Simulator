// Host test: compiles lib/obdsim with g++ and plays scan tool against it.
//   cd test/host && make        (or: g++ -std=c++17 -I../../lib/obdsim/src ...)
// It checks the captured raw bytes come back byte-for-byte, ISO-TP framing,
// the DTC tier lifecycle, Mode 04, permanent codes and readiness.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "pid_codec.h"
#include "simulator.h"

using namespace obdsim;

static int fails = 0, checks = 0;
#define CHECK(c, ...)                                   \
  do {                                                  \
    checks++;                                           \
    if (!(c)) {                                         \
      fails++;                                          \
      printf("FAIL %s:%d: ", __FILE__, __LINE__);       \
      printf(__VA_ARGS__);                              \
      printf("\n");                                     \
    }                                                   \
  } while (0)

static std::vector<CanFrame> bus;
static bool txHook(const CanFrame& f, void*) { bus.push_back(f); return true; }

struct Tester {
  Simulator& sim;
  uint64_t us = 0;
  uint32_t ms = 0;
  explicit Tester(Simulator& s) : sim(s) {}
  void advance(uint32_t dms) {
    for (uint32_t i = 0; i < dms; i += 10) {
      ms += 10; us += 10000;
      sim.tick(ms);
      sim.poll(us);
    }
  }
  // Send a single-frame request; reassemble every responder's answer, sending
  // flow control (BS 0, STmin 0) to its physical ID when a first frame arrives.
  std::vector<std::pair<uint32_t, std::vector<uint8_t>>> req(uint32_t id, std::vector<uint8_t> d) {
    bus.clear();
    CanFrame f; f.id = id; f.dlc = 8; memset(f.data, 0x55, 8);
    f.data[0] = (uint8_t)d.size();
    memcpy(f.data + 1, d.data(), d.size());
    sim.onFrame(f, us);
    std::vector<std::pair<uint32_t, std::vector<uint8_t>>> out;
    struct Rx { uint32_t id; std::vector<uint8_t> buf; uint16_t len; uint8_t sn; };
    std::vector<Rx> rx;
    size_t seen = 0;
    for (int loop = 0; loop < 400; loop++) {
      while (seen < bus.size()) {
        CanFrame r = bus[seen++];
        CHECK(r.dlc == 8, "DLC must be 8");
        uint8_t pci = r.data[0] >> 4;
        if (pci == 0) out.push_back({r.id, std::vector<uint8_t>(r.data + 1, r.data + 1 + (r.data[0] & 0xF))});
        else if (pci == 1) {
          Rx x{r.id, std::vector<uint8_t>(r.data + 2, r.data + 8), (uint16_t)(((r.data[0] & 0xF) << 8) | r.data[1]), 1};
          rx.push_back(x);
          CanFrame fc; fc.id = r.id - 8; fc.dlc = 8; memset(fc.data, 0x55, 8);
          fc.data[0] = 0x30; fc.data[1] = 0; fc.data[2] = 0;
          sim.onFrame(fc, us);
        } else if (pci == 2) {
          for (auto& x : rx) if (x.id == r.id) {
            CHECK((r.data[0] & 0xF) == (x.sn & 0xF), "CF sequence %u expected %u", r.data[0] & 0xF, x.sn & 0xF);
            x.sn++;
            for (int k = 1; k < 8 && x.buf.size() < x.len; k++) x.buf.push_back(r.data[k]);
          }
        }
      }
      us += 1000; sim.poll(us);
    }
    for (auto& x : rx) {
      CHECK(x.buf.size() == x.len, "multi-frame from %03X incomplete %zu/%u", x.id, x.buf.size(), x.len);
      out.push_back({x.id, x.buf});
    }
    return out;
  }
  std::vector<uint8_t> one(uint32_t id, std::vector<uint8_t> d, uint32_t from) {
    for (auto& r : req(id, d)) if (r.first == from) return r.second;
    return {};
  }
};

static std::string hex(const std::vector<uint8_t>& v) {
  std::string s; char b[4];
  for (auto x : v) { snprintf(b, 4, "%02X ", x); s += b; }
  return s;
}
static bool eq(const std::vector<uint8_t>& v, std::vector<uint8_t> w) { return v == w; }

static std::vector<uint16_t> codes(Tester& t, uint8_t sid, uint32_t from) {
  auto r = t.one(0x7DF, {sid}, from);
  std::vector<uint16_t> c;
  if (r.size() < 2) return c;
  for (size_t i = 2; i + 1 < r.size(); i += 2) c.push_back((r[i] << 8) | r[i + 1]);
  return c;
}
static bool hasCode(const std::vector<uint16_t>& v, uint16_t c) {
  for (auto x : v) if (x == c) return true;
  return false;
}

// Every listed PID must have an encoder (or a raw payload) in every profile.
static void testEncoders() {
  for (uint8_t sl = 0; sl < profileCount(); sl++) {
    const Profile* p = profileAt(sl);
    LiveState s;
    for (uint8_t mi = 0; mi < p->nModules; mi++) {
      const ModuleDef& m = p->modules[mi];
      PidCtx c{p, &m, &s, {0}, 0};
      for (uint8_t k = 0; k < m.nPids; k++) {
        uint8_t buf[64];
        int n = encodePid(m.pids[k], c, buf);
        CHECK(n > 0, "%s %s PID %02X has no encoder", p->key, m.acronym, m.pids[k]);
      }
    }
    if (p->vin) CHECK(vinValid(p->vin), "%s VIN check digit", p->key);
  }
}

static void testVersa() {
  Simulator sim; sim.setTx(txHook, nullptr);
  CHECK(sim.loadProfile(0, 0), "load versa");
  Tester t(sim); t.advance(200);
  // PID 01 as captured
  CHECK(eq(t.one(0x7DF, {0x01, 0x01}, 0x7E8), {0x41, 0x01, 0x81, 0x07, 0xE5, 0xA5}), "versa ECM PID01 %s", hex(t.one(0x7DF, {1, 1}, 0x7E8)).c_str());
  CHECK(eq(t.one(0x7DF, {0x01, 0x01}, 0x7E9), {0x41, 0x01, 0x00, 0x04, 0x00, 0x00}), "versa TCM PID01");
  // both answer 0100
  auto r = t.req(0x7DF, {0x01, 0x00});
  CHECK(r.size() == 2, "two responders to 0100, got %zu", r.size());
  // idle values re-encode to the captured bytes
  auto ect = t.one(0x7E0, {0x01, 0x05}, 0x7E8);
  CHECK(ect.size() == 3 && ect[2] == 90, "ECT 50 C raw 0x5A got %s", hex(ect).c_str());
  auto tect = t.one(0x7E1, {0x01, 0x05}, 0x7E9);
  CHECK(tect.size() == 3 && tect[2] == 92, "TCM ECT +2");
  auto rpm = t.one(0x7E0, {0x01, 0x0C}, 0x7E8);
  CHECK(rpm.size() == 4 && abs(((rpm[2] << 8) | rpm[3]) / 4 - 900) < 60, "rpm ~900 got %s", hex(rpm).c_str());
  auto c1 = t.one(0x7E0, {0x01, 0x1C}, 0x7E8), c2 = t.one(0x7E1, {0x01, 0x1C}, 0x7E9);
  CHECK(c1.size() == 3 && c1[2] == 0x01 && c2.size() == 3 && c2[2] == 0x0D, "PID 1C per module");
  // multi-PID request
  auto mp = t.one(0x7E0, {0x01, 0x0C, 0x0D, 0x05}, 0x7E8);
  CHECK(mp.size() == 1 + 3 + 2 + 2 && mp[1] == 0x0C && mp[4] == 0x0D && mp[6] == 0x05, "multi PID %s", hex(mp).c_str());
  // unsupported PID: silence
  CHECK(t.req(0x7DF, {0x01, 0x0B}).empty(), "MAP unsupported on Versa: silent");
  // VIN multi-frame
  auto vin = t.one(0x7DF, {0x09, 0x02}, 0x7E8);
  CHECK(vin.size() == 20 && memcmp(vin.data() + 3, "3N1CN7AP3CL500456", 17) == 0, "VIN %s", hex(vin).c_str());
  CHECK(t.one(0x7DF, {0x09, 0x02}, 0x7E9).empty(), "TCM no VIN");
  auto name = t.one(0x7E1, {0x09, 0x0A}, 0x7E9);
  CHECK(name.size() == 23 && memcmp(name.data() + 3, "TCM", 3) == 0 && name[7] == '-', "ECU name");
  // Codes as captured
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x0444)), "P0444 confirmed");
  CHECK(hasCode(codes(t, 7, 0x7E8), P(0x0444)), "P0444 pending");
  auto perm = codes(t, 0x0A, 0x7E8);
  CHECK(perm.size() == 4, "4 permanent ECM, got %zu", perm.size());
  CHECK(codes(t, 0x0A, 0x7E9).size() == 2, "TCM 2 permanent U codes");
  CHECK(codes(t, 3, 0x7E9).empty(), "TCM 0 confirmed");
  // Freeze frame
  auto ff = t.one(0x7E0, {0x02, 0x02, 0x00}, 0x7E8);
  CHECK(eq(ff, {0x42, 0x02, 0x00, 0x04, 0x44}), "FF DTC %s", hex(ff).c_str());
  auto ffe = t.one(0x7E0, {0x02, 0x05, 0x00}, 0x7E8);
  CHECK(ffe.size() == 4 && ffe[3] == 87, "FF ECT 47 C");
  auto ffr = t.one(0x7E0, {0x02, 0x0C, 0x00}, 0x7E8);
  CHECK(ffr.size() == 5 && ((ffr[3] << 8) | ffr[4]) == 1137 * 4, "FF rpm 1137");
  // Mode 06
  auto m6 = t.one(0x7E0, {0x06, 0x01}, 0x7E8);
  CHECK(m6.size() == 1 + 12 * 9 && m6[1] == 0x01 && m6[2] == 0x83, "Mode 06 MID01 %zu", m6.size());
  // Mode 06 misfire: cylinder 3 (MID A4) at 84 of 100 counts, no code
  auto mf = t.one(0x7E0, {0x06, 0xA4}, 0x7E8);
  CHECK(mf.size() == 1 + 2 * 9 && mf[1] == 0xA4 && mf[2] == 0x0B, "Mode 06 misfire cyl3 %zu", mf.size());
  CHECK(mf.size() == 19 && ((mf[13] << 8) | mf[14]) == 84 && ((mf[17] << 8) | mf[18]) == 100,
        "cyl3 current 84/100");
  CHECK(!hasCode(codes(t, 3, 0x7E8), P(0x0303)), "no P0303 below threshold");
  // Mode 04: codes go, permanents stay, monitors reset
  auto ok = t.one(0x7DF, {0x04}, 0x7E8);
  CHECK(eq(ok, {0x44}), "44");
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x1000)) && codes(t, 3, 0x7E8).size() == 1, "cleared, P1000 only");
  CHECK(codes(t, 0x0A, 0x7E8).size() == 4, "permanent survive Mode 04");
  CHECK(eq(t.one(0x7DF, {0x01, 0x01}, 0x7E8), {0x41, 0x01, 0x01, 0x77, 0xE5, 0xE5}), "after clear: P1000, all monitors incomplete");
  // P0444 comes back: restart -> pending (no MIL) -> restart -> confirmed
  sim.setKey(false, t.ms); t.advance(100); sim.setKey(true, t.ms); sim.start(t.ms); t.advance(8000);
  CHECK(hasCode(codes(t, 7, 0x7E8), P(0x0444)) && !hasCode(codes(t, 3, 0x7E8), P(0x0444)), "pending after start 1");
  CHECK((t.one(0x7DF, {1, 1}, 0x7E8)[2] & 0x80) == 0, "no MIL yet");
  sim.stall(); t.advance(100); sim.start(t.ms); t.advance(8000);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x0444)), "confirmed after start 2");
  CHECK((t.one(0x7DF, {1, 1}, 0x7E8)[2] & 0x80) != 0, "MIL on");
  // ECM offline -> TCM U0100, ECM silent
  uint8_t ecmoff = 4;
  sim.setFault(ecmoff, true); t.advance(6000);
  CHECK(t.one(0x7DF, {0x01, 0x00}, 0x7E8).empty(), "ECM silent");
  CHECK(hasCode(codes(t, 0x0A, 0x7E9), U(0x0100)), "TCM U0100 permanent");
  sim.setFault(ecmoff, false);
  sim.setKey(false, t.ms); t.advance(100); sim.setKey(true, t.ms); t.advance(100);
  CHECK(!hasCode(codes(t, 0x0A, 0x7E9), U(0x0100)), "U0100 permanent clears on key cycle with ECM");
}

static void testVersaP0340() {
  // P0340 + P1000 readiness (Greg, Dec 19, 2026).
  Simulator sim; sim.setTx(txHook, nullptr);
  CHECK(sim.loadProfile(0, 0), "load versa p0340");
  Tester t(sim); t.advance(200);
  sim.setFault(5, true);   // P0340 toggle
  auto p1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(p1.size() == 6 && (p1[3] & 0x40), "CCM incomplete with P0340, byte B %02X", p1.size() == 6 ? p1[3] : 0);
  // Long crank: 5 s instead of the normal 0.9 s.
  sim.setKey(false, t.ms); t.advance(100); sim.setKey(true, t.ms); sim.start(t.ms);
  t.advance(3000);
  CHECK(!sim.live().running && sim.cranking(), "still cranking at 3 s");
  // Cranking rpm must reach the scan tool, not just the LCD: PID 0C
  // during the long crank reads the model's 220 rpm (raw 880).
  auto pr = t.one(0x7DF, {1, 0x0C}, 0x7E8);
  CHECK(pr.size() == 4 && ((pr[2] << 8) | pr[3]) == 880,
        "crank rpm on PID 0C %s", hex(pr).c_str());
  t.advance(2500);
  CHECK(sim.live().running, "caught after ~5 s crank");
  t.advance(11000);   // continuous trigger: pending at 5 s, confirmed at 10 s
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x0340)), "P0340 confirmed");
  CHECK(hasCode(codes(t, 0x0A, 0x7E8), P(0x0340)), "P0340 permanent");
  // Clear: P1000 sets, all ECM monitors incomplete, MIL off.
  t.one(0x7DF, {0x04}, 0x7E8);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x1000)), "P1000 after clear");
  CHECK(!hasCode(codes(t, 3, 0x7E8), P(0x0340)), "P0340 cleared from confirmed");
  p1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(eq(p1, {0x41, 0x01, 0x01, 0x77, 0xE5, 0xE5}), "all monitors incomplete %s", hex(p1).c_str());
  // Test drive with toggles still on: P1000 and CCM stay.
  sim.setEct(90); sim.setFuel(50); sim.setVss(60); sim.settings.driveCycleSec = 60;
  t.advance(65000);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x1000)), "P1000 stays while toggles on");
  p1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(p1.size() == 6 && (p1[3] & 0x40), "CCM still incomplete, toggle on");
  // Toggles off, completed drive cycle: monitors complete, P1000 clears.
  sim.setFault(5, false); sim.setFault(0, false);   // P0340 and stock P0444
  t.one(0x7DF, {0x04}, 0x7E8);   // clear again after the repair
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x1000)), "P1000 resets on the repair clear");
  t.advance(65000);
  CHECK(!hasCode(codes(t, 3, 0x7E8), P(0x1000)), "P1000 clears after clean drive cycle");
  p1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(eq(p1, {0x41, 0x01, 0x00, 0x07, 0xE5, 0x00}), "all monitors complete %s", hex(p1).c_str());
  CHECK(!hasCode(codes(t, 0x0A, 0x7E8), P(0x0340)), "P0340 permanent erased");
  // Normal crank is back to 0.9 s, same as the other vehicles.
  sim.setVss(0); sim.stall(); t.advance(100); sim.start(t.ms); t.advance(500);
  CHECK(!sim.live().running, "normal crank still turning at 0.5 s");
  t.advance(600);
  CHECK(sim.live().running, "normal crank catches at 0.9 s");
}

static void testImpala() {
  Simulator sim; sim.setTx(txHook, nullptr);
  CHECK(sim.loadProfile(1, 0), "load impala");
  Tester t(sim); t.advance(200);
  auto r = t.req(0x7DF, {0x01, 0x00});
  CHECK(r.size() == 3, "3 responders, got %zu", r.size());
  auto p1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(eq(p1, {0x41, 0x01, 0x81, 0x27, 0xE5, 0xE5}), "impala PID01 %s", hex(p1).c_str());
  CHECK(eq(t.one(0x7E0, {1, 0x23}, 0x7E8), {0x41, 0x23, 0x01, 0x8E}), "rail 0x018E");
  CHECK(eq(t.one(0x7E0, {1, 0x32}, 0x7E8), {0x41, 0x32, 0xFE, 0x2A}), "evap 0xFE2A");
  CHECK(eq(t.one(0x7E0, {1, 0x0A}, 0x7E8), {0x41, 0x0A, 0x5C}), "fuel press 0x5C");
  CHECK(eq(t.one(0x7E0, {1, 0x3C}, 0x7E8), {0x41, 0x3C, 0x13, 0x88}), "cat 0x1388");
  CHECK(eq(t.one(0x7E0, {1, 0x07}, 0x7E8), {0x41, 0x07, 0x77}), "LTFT B1 0x77");
  CHECK(eq(t.one(0x7E0, {1, 0x09}, 0x7E8), {0x41, 0x09, 0x73}), "LTFT B2 0x73");
  CHECK(eq(t.one(0x7E0, {1, 0x46}, 0x7E8), {0x41, 0x46, 0x41}), "ambient 0x41");
  CHECK(eq(t.one(0x7E0, {1, 0x2E}, 0x7E8), {0x41, 0x2E, 0x31}), "purge 0x31");
  CHECK(eq(t.one(0x7E0, {1, 0x44}, 0x7E8), {0x41, 0x44, 0x7F, 0xDF}), "EQ 0x7FDF");
  CHECK(eq(t.one(0x7E0, {1, 0x52}, 0x7E8), {0x41, 0x52, 0x07}), "ethanol 0x07");
  auto o2 = t.one(0x7E0, {1, 0x15}, 0x7E8);
  // B1S2 slow-switches (half-worn cat, Greg Dec 23, 2026): anywhere
  // in the 0.17-0.73 V band, trim byte FF.
  CHECK(o2.size() == 4 && o2[2] >= 0x22 && o2[2] <= 0x92 && o2[3] == 0xFF,
        "B1S2 slow-switch band FF got %s", hex(o2).c_str());
  CHECK(eq(t.one(0x7E3, {1, 0x0A}, 0x7EB), {0x41, 0x0A, 0x5C}), "7EB fuel press");
  // P0118 FF ECT -40
  CHECK(eq(t.one(0x7E0, {0x02, 0x05, 0x00}, 0x7E8), {0x42, 0x05, 0x00, 0x00}), "FF ECT -40");
  // Fault: P0118 toggle -> ECT -40 live, pending in 5 s, confirmed after another 5 s
  t.one(0x7DF, {0x04}, 0x7E8);
  CHECK(codes(t, 0x0A, 0x7E8).size() == 1, "P0118 permanent survives clear");
  sim.setFault(0, true); t.advance(300);
  CHECK(eq(t.one(0x7E0, {1, 0x05}, 0x7E8), {0x41, 0x05, 0x00}), "live ECT -40");
  t.advance(5200);
  CHECK(hasCode(codes(t, 7, 0x7E8), P(0x0118)) && codes(t, 3, 0x7E8).empty(), "P0118 pending");
  CHECK(eq(t.one(0x7E0, {0x02, 0x05, 0x00}, 0x7E8), {0x42, 0x05, 0x00, 0x00}), "new FF ECT -40");
  t.advance(5200);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x0118)), "P0118 confirmed");
  // Drive cycle with the fault still on: permanent stays
  sim.setVss(60); sim.settings.driveCycleSec = 60; t.advance(65000);
  CHECK(hasCode(codes(t, 0x0A, 0x7E8), P(0x0118)), "perm stays while fault active");
  // Repair, clear, drive: permanent erased, monitors complete
  sim.setFault(0, false); sim.setFuel(50);   // EVAP window 15-85%
  t.one(0x7DF, {0x04}, 0x7E8); t.advance(65000);
  CHECK(codes(t, 0x0A, 0x7E8).empty(), "perm erased after passing drive cycle");
  auto p1b = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(p1b.size() == 6 && p1b[5] == 0x00 && (p1b[3] & 0x70) == 0, "all monitors complete %s", hex(p1b).c_str());
  CHECK(t.one(0x7E0, {1, 0x31}, 0x7E8)[3] > 0, "distance since clear counts");
  // TCM fault -> P0700 in ECM
  sim.setFault(1, true); t.advance(10500);
  CHECK(hasCode(codes(t, 3, 0x7EA), P(0x0751)), "TCM P0751");
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x0700)), "ECM P0700");
  sim.setFault(1, false);
  // FPCM fuel pressure sensor circuit high -> P018D in FPCM, P069E in
  // ECM, PID 0A pegged at the 743 kPa sensor limit (raw 248) in both.
  sim.setFault(3, true); t.advance(300);
  CHECK(eq(t.one(0x7E3, {1, 0x0A}, 0x7EB), {0x41, 0x0A, 248}), "FPCM fuel press at limit");
  CHECK(eq(t.one(0x7E0, {1, 0x0A}, 0x7E8), {0x41, 0x0A, 248}), "ECM fuel press at limit");
  t.advance(10500);
  CHECK(hasCode(codes(t, 3, 0x7EB), P(0x018D)), "FPCM P018D");
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x069E)), "ECM P069E");
  CHECK((t.one(0x7DF, {1, 1}, 0x7E8)[2] & 0x80) != 0, "MIL on for P069E");
  // Mode 06 catalysts: healthy, well under the 0.75 limit (contrast Raptor)
  auto c1 = t.one(0x7E0, {0x06, 0x21}, 0x7E8);
  auto c2 = t.one(0x7E0, {0x06, 0x22}, 0x7E8);
  CHECK(c1.size() == 10 && ((c1[4] << 8) | c1[5]) == 11469 && ((c1[8] << 8) | c1[9]) == 24590,
        "cat bank1 0.35/0.75 healthy");
  CHECK(c2.size() == 10 && ((c2[4] << 8) | c2[5]) == 12452, "cat bank2 0.38/0.75 healthy");
}

static void testSierra() {
  Simulator sim; sim.setTx(txHook, nullptr);
  CHECK(sim.loadProfile(2, 0), "load sierra");
  Tester t(sim); t.advance(200);
  CHECK(t.req(0x7DF, {0x01, 0x00}).size() == 3, "3 responders");
  auto aecd = t.one(0x7E0, {1, 0x81}, 0x7E8);
  CHECK(aecd.size() == 43, "PID 81 43 bytes (multi-frame) got %zu", aecd.size());
  auto e81 = t.one(0x7E6, {1, 0x81}, 0x7EE);
  CHECK(e81.size() == 43, "7EE PID 81");
  auto tq = t.one(0x7E0, {1, 0x63}, 0x7E8);
  CHECK(eq(tq, {0x41, 0x63, 0x04, 0xDB}), "ref torque 1243 Nm");
  auto fl = t.one(0x7E0, {1, 0x2F}, 0x7E8);
  CHECK(fl.size() == 3 && fl[2] == 96, "fuel 37.6 %% raw 96");
  auto ld = t.one(0x7E0, {1, 0x04}, 0x7E8);
  CHECK(ld.size() == 3 && ld[2] == 25, "load 9.8 %% raw 25");
  auto p51 = t.one(0x7E0, {1, 0x51}, 0x7E8);
  CHECK(eq(p51, {0x41, 0x51, 0x04}), "diesel");
  auto p1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(p1.size() == 6 && (p1[3] & 0x08), "compression bit");
  auto big = t.one(0x7E0, {1, 0x0C, 0x6D, 0x70, 0x78, 0x7F, 0x83}, 0x7E8);
  CHECK(big.size() == 1 + 3 + 12 + 11 + 10 + 14 + 10, "6-PID diesel multi-frame %zu", big.size());
  auto rail = t.one(0x7E0, {1, 0x6D}, 0x7E8);
  CHECK(rail.size() == 13 && ((rail[4] << 8) | rail[5]) > 3200, "rail actual ~3253 x10 kPa");
  // P1339 key-on logic: clear, key cycle -> pending, key cycle -> confirmed
  t.one(0x7DF, {0x04}, 0x7E8);
  sim.setKey(false, t.ms); t.advance(100); sim.setKey(true, t.ms); t.advance(2500);
  CHECK(hasCode(codes(t, 7, 0x7E8), P(0x1339)) && codes(t, 3, 0x7E8).empty(), "P1339 pending");
  sim.setKey(false, t.ms); t.advance(100); sim.setKey(true, t.ms); t.advance(2500);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x1339)), "P1339 confirmed");
  // P0471 EBP skew: KOEO correlation fails by +15 kPa (Dec 19, 2026)
  sim.setFault(3, true);
  sim.stall(); t.advance(200);
  auto ebp = t.one(0x7E0, {1, 0x73}, 0x7E8);
  auto map = t.one(0x7E0, {1, 0x0B}, 0x7E8);
  auto baro = t.one(0x7E0, {1, 0x33}, 0x7E8);
  CHECK(ebp.size() == 7 && map.size() == 3 && baro.size() == 3, "EBP/MAP/BARO served");
  if (ebp.size() == 7 && map.size() == 3 && baro.size() == 3) {
    float ebpKpa = ((ebp[3] << 8) | ebp[4]) / 100.0f;
    float mapKpa = map[2] * 430.0f / 255.0f;   // Sierra PID 4F MAP scaling
    CHECK(mapKpa > baro[2] - 2 && mapKpa < baro[2] + 2, "MAP == BARO at KOEO: %.1f vs %d", mapKpa, baro[2]);
    CHECK(ebpKpa > baro[2] + 14 && ebpKpa < baro[2] + 16,
          "EBP skewed +15 at KOEO: %.1f vs baro %d", ebpKpa, baro[2]);
  }
  sim.setKey(false, t.ms); t.advance(100); sim.setKey(true, t.ms); t.advance(2500);
  CHECK(hasCode(codes(t, 7, 0x7E8), P(0x0471)), "P0471 pending after key-on check");
  sim.setKey(false, t.ms); t.advance(100); sim.setKey(true, t.ms); t.advance(2500);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x0471)), "P0471 confirmed second key cycle");
  sim.setFault(3, false);
  // Mode 08 service regen + Mode 06 B2 story (Greg, Dec 22, 2026).
  sim.start(t.ms); t.advance(3000);
  CHECK(sim.live().running, "sierra running for regen test");
  auto m06pre = t.one(0x7E0, {0x06, 0xB2}, 0x7E8);
  CHECK(m06pre.size() == 1 + 6 * 9, "B2 records served %zu", m06pre.size());
  // First B2 record is F8 high delta pressure: 480 = 4.80 kPa near fault.
  CHECK(m06pre.size() > 9 && ((m06pre[4] << 8) | m06pre[5]) == 480,
        "B2/F8 near fault before regen");
  auto dpfPre = t.one(0x7E0, {1, 0x7A}, 0x7E8);
  int deltaPre = dpfPre.size() == 9 ? (int16_t)((dpfPre[3] << 8) | dpfPre[4]) : 0;
  CHECK(deltaPre > 150, "DPF delta high before regen, raw %d", deltaPre);
  sim.setEct(40);
  CHECK(eq(t.one(0x7E0, {0x08, 0x02}, 0x7E8), {0x7F, 0x08, 0x22}),
        "regen refused cold: conditionsNotCorrect");
  sim.setEct(81);
  CHECK(eq(t.one(0x7E0, {0x08, 0x02}, 0x7E8), {0x7F, 0x08, 0x22}),
        "regen refused with P0471 confirmed");
  t.one(0x7DF, {0x04}, 0x7E8);   // clear P0471/P1339
  sim.setVss(10);
  CHECK(eq(t.one(0x7E0, {0x08, 0x02}, 0x7E8), {0x7F, 0x08, 0x22}),
        "regen refused rolling");
  sim.setVss(0); sim.setApp(20, t.ms, true);
  CHECK(eq(t.one(0x7E0, {0x08, 0x02}, 0x7E8), {0x7F, 0x08, 0x22}),
        "regen refused pedal down");
  sim.setApp(0, t.ms, true);
  CHECK(eq(t.one(0x7E0, {0x08, 0x02}, 0x7E8), {0x48, 0x02, 0x01}),
        "regen proceeding");
  t.advance(5000);
  CHECK(sim.live().rpm > 1400 && sim.live().rpm < 1600,
        "regen holds ~1500 rpm, got %.0f", sim.live().rpm);
  CHECK(eq(t.one(0x7E0, {0x08, 0x02}, 0x7E8), {0x48, 0x02, 0x01}),
        "regen still in progress on poll");
  t.advance(60000);
  CHECK(eq(t.one(0x7E0, {0x08, 0x02}, 0x7E8), {0x48, 0x02, 0x00}),
        "regen complete on poll");
  CHECK(!sim.requestRegen(), "second regen inhibited, soot already low");
  auto m06post = t.one(0x7E0, {0x06, 0xB2}, 0x7E8);
  CHECK(m06post.size() > 9 && ((m06post[4] << 8) | m06post[5]) == 120,
        "B2/F8 healthy after regen");
  auto dpfPost = t.one(0x7E0, {1, 0x7A}, 0x7E8);
  int deltaPost = dpfPost.size() == 9 ? (int16_t)((dpfPost[3] << 8) | dpfPost[4]) : 0;
  CHECK(deltaPost > 0 && deltaPost < deltaPre,
        "DPF delta lower but above zero after regen, raw %d vs %d", deltaPost, deltaPre);
  // Key off: silent
  sim.setKey(false, t.ms); t.advance(100);
  CHECK(t.req(0x7DF, {0x01, 0x00}).empty(), "key off silent");
}

static void testGlitch() {
  Simulator sim; sim.setTx(txHook, nullptr);
  sim.loadProfile(1, 0);
  Tester t(sim); t.advance(200);
  t.one(0x7DF, {0x04}, 0x7E8);   // the Impala loads with P0118 stored; start clean
  sim.setGlitchMode(GlitchMode::Script, t.ms);
  CHECK(sim.glitchCount() == kGlitchFrames, "script frames %u", sim.glitchCount());
  sim.glitchSeek(12 * 20 + 5);   // inside the ECT dropout
  t.advance(10000);              // paused on the glitch frame for 10 s
  CHECK(eq(t.one(0x7E0, {1, 0x05}, 0x7E8), {0x41, 0x05, 0x00}), "paused frame serves ECT -40");
  CHECK(codes(t, 7, 0x7E8).empty(), "no pending from a paused glitch");
  sim.setGlitchMode(GlitchMode::Random, t.ms); t.advance(60000);
  CHECK(!hasCode(codes(t, 7, 0x7E8), P(0x0118)), "random glitches set nothing");
  sim.setGlitchMode(GlitchMode::Off, t.ms); t.advance(200);
  CHECK(t.one(0x7E0, {1, 0x05}, 0x7E8)[2] == 125, "live ECT back");
}

static void testRaptor() {
  // 2017 F-150 Raptor, no capture: underboost + lean both banks,
  // stalls at idle (Greg, Dec 19, 2026).
  Simulator sim; sim.setTx(txHook, nullptr);
  CHECK(sim.loadProfile(3, 0), "load raptor");
  Tester t(sim); t.advance(200);
  CHECK(t.req(0x7DF, {0x01, 0x00}).size() == 2, "PCM + TCM responders");
  auto conf = codes(t, 3, 0x7E8);
  CHECK(hasCode(conf, P(0x0299)) && hasCode(conf, P(0x0171)) && hasCode(conf, P(0x0174)),
        "P0299/P0171/P0174 confirmed");
  CHECK(codes(t, 0x0A, 0x7E8).size() == 3, "3 permanent");
  CHECK((t.one(0x7DF, {1, 1}, 0x7E8)[2] & 0x80) != 0, "MIL on");
  // Lean live data: LTFT +18/+19, STFT on top of it
  auto lt1 = t.one(0x7E0, {1, 0x07}, 0x7E8), lt2 = t.one(0x7E0, {1, 0x09}, 0x7E8);
  CHECK(lt1.size() == 3 && lt1[2] > 145, "LTFT B1 driven up, raw %d", lt1.size() == 3 ? lt1[2] : -1);
  CHECK(lt2.size() == 3 && lt2[2] > 145, "LTFT B2 driven up, raw %d", lt2.size() == 3 ? lt2[2] : -1);
  auto st1 = t.one(0x7E0, {1, 0x06}, 0x7E8);
  CHECK(st1.size() == 3 && st1[2] > 135, "STFT B1 on top, raw %d", st1.size() == 3 ? st1[2] : -1);
  // Idle stall: fresh start at 0 APP / 0 VSS, warning flicker about
  // 2 s after it catches, then dead to KOEO, rpm 0.
  sim.setKey(false, t.ms); t.advance(100); sim.setKey(true, t.ms); sim.start(t.ms);
  t.advance(3200);   // 0.9 s crank + ~2.3 s running
  CHECK(sim.stallWarning(), "impending-stall warning (LED flicker) at ~2 s");
  CHECK(sim.live().running, "still running during warning");
  t.advance(2500);
  CHECK(!sim.live().running && sim.live().keyOn, "stalled, key still on");
  CHECK(sim.live().rpm == 0, "rpm 0 after stall");
  // Throttle above 10% keeps it alive, trims still poor.
  sim.start(t.ms); sim.setApp(20, t.ms, true); t.advance(6000);
  CHECK(sim.live().running && !sim.stallWarning(), "throttle saves it");
  auto lt1b = t.one(0x7E0, {1, 0x07}, 0x7E8);
  CHECK(lt1b.size() == 3 && lt1b[2] > 145, "trims still poor on throttle");
  // Back to idle: it dies again.
  sim.setApp(0, t.ms, true); t.advance(5000);
  CHECK(!sim.live().running, "stalls again back at idle");
  // Pedal drift: released APP settles at 10%, not zero, and 10%
  // keeps the lean truck alive (Greg, Dec 19, 2026).
  sim.start(t.ms); sim.setApp(50, t.ms); t.advance(6000);
  CHECK(sim.live().running, "running after pedal release");
  CHECK(sim.appKnob() == 10.0f, "APP drifted to 10, got %.0f", sim.appKnob());
  // Lean-cooked cats: rear O2 switches in sympathy with the front
  // (sample 3 s), Mode 06 near P0420/P0430 without setting them.
  float rearMin = 9, rearMax = -9;
  for (int i = 0; i < 60; i++) { t.advance(50);
    float v = sim.served().o2v[1];
    if (v < rearMin) rearMin = v; if (v > rearMax) rearMax = v; }
  CHECK(rearMax - rearMin > 0.3f, "rear O2 switching, swing %.2f V", rearMax - rearMin);
  auto wb = t.one(0x7E0, {1, 0x34}, 0x7E8);
  CHECK(wb.size() == 6, "PID 34 wideband lambda+current served");
  auto rc1 = t.one(0x7E0, {0x06, 0x21}, 0x7E8);
  CHECK(rc1.size() == 10 && ((rc1[4] << 8) | rc1[5]) == 22282,
        "raptor cat bank1 0.68/0.75 near P0420");
  // VSS ramps rpm up too, and rolling prevents the stall even at
  // 0 APP. Stall only at 0 throttle and 0 VSS (Greg, Dec 19, 2026).
  sim.setApp(0, t.ms, true); sim.setVss(80); t.advance(6000);
  CHECK(sim.live().rpm > 1800, "VSS 80 draws rpm up, got %.0f", sim.live().rpm);
  CHECK(sim.live().running && !sim.stallWarning(), "no stall rolling at 0 APP");
  sim.setVss(0); t.advance(5000);
  CHECK(!sim.live().running, "stalls at 0 APP and 0 VSS");
  sim.start(t.ms); sim.setApp(5, t.ms, true); t.advance(6000);
  CHECK(sim.live().running, "any throttle at all prevents the stall");
  sim.setApp(0, t.ms, true); t.advance(5000);
  CHECK(!sim.live().running, "back to 0/0, stalls again");
  // Mode 06: both faults on, 85/80 and 81/84 report FAIL values;
  // supported-MID bitmaps match Greg's chart photos.
  auto bm0 = t.one(0x7E0, {0x06, 0x00}, 0x7E8);
  CHECK(eq(bm0, {0x46, 0x00, 0xCC, 0x00, 0x00, 0x01}), "M06 bitmap 00 %s", hex(bm0).c_str());
  auto bmA = t.one(0x7E0, {0x06, 0xA0}, 0x7E8);
  CHECK(eq(bmA, {0x46, 0xA0, 0xFE, 0x00, 0x00, 0x00}), "M06 bitmap A0 %s", hex(bmA).c_str());
  auto b0 = t.one(0x7E0, {0x06, 0x85}, 0x7E8);
  CHECK(b0.size() == 10 && ((b0[4] << 8) | b0[5]) == 5200, "85/80 fail value while P0299 on");
  auto f81 = t.one(0x7E0, {0x06, 0x81}, 0x7E8);
  CHECK(f81.size() == 19 && ((f81[4] << 8) | f81[5]) == 1800, "81/84 fail value while lean on");
  // Separation: boost fault alone - no stall, trims normal, B0 fails.
  sim.setFault(1, false); sim.setApp(0, t.ms, true); sim.start(t.ms); t.advance(6000);
  CHECK(sim.live().running && !sim.stallWarning(), "P0299 alone does not stall");
  auto ltB = t.one(0x7E0, {1, 0x07}, 0x7E8);
  CHECK(ltB.size() == 3 && ltB[2] < 140, "P0299 alone trims normal, raw %d", ltB.size() == 3 ? ltB[2] : -1);
  auto f81b = t.one(0x7E0, {0x06, 0x81}, 0x7E8);
  CHECK(f81b.size() == 19 && ((f81b[4] << 8) | f81b[5]) == 1410, "81/84 back to near-fail, lean off");
  // Lean alone: vacuum-leak trims fade with pedal.
  sim.setFault(0, false); sim.setFault(1, true); sim.setApp(80, t.ms, true); t.advance(1000);
  auto ltHi = t.one(0x7E0, {1, 0x07}, 0x7E8);
  sim.setApp(10, t.ms, true); t.advance(1000);
  auto ltLo = t.one(0x7E0, {1, 0x07}, 0x7E8);
  CHECK(ltLo.size() == 3 && ltHi.size() == 3 && ltLo[2] > ltHi[2] + 20,
        "vacuum leak: LTFT low APP raw %d vs high APP raw %d", ltLo[2], ltHi[2]);
  auto b0b = t.one(0x7E0, {0x06, 0x85}, 0x7E8);
  CHECK(b0b.size() == 10 && ((b0b[4] << 8) | b0b[5]) == 4200, "85/80 near-fail, boost fault off");
  // Repair: both toggles off, starts and idles, trims normalize.
  sim.setFault(1, false); sim.setApp(0, t.ms, true); sim.start(t.ms); t.advance(6000);
  CHECK(sim.live().running && !sim.stallWarning(), "repaired: idles");
  auto lt1c = t.one(0x7E0, {1, 0x07}, 0x7E8);
  CHECK(lt1c.size() == 3 && lt1c[2] < 140, "LTFT normal after repair, raw %d",
        lt1c.size() == 3 ? lt1c[2] : -1);
  // Two-trip + P1000 (Greg, Dec 20, 2026): clear sets P1000, MIL
  // off, monitors incomplete. Lean fault back on with true two-trip
  // timing: first trip pending only, second trip confirmed +
  // permanent + MIL. Repair, clear, clean drive cycle: P1000 gone.
  t.one(0x7DF, {0x04}, 0x7E8);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x1000)), "raptor P1000 after clear");
  auto rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && !(rp1[2] & 0x80) && rp1[5] != 0,
        "raptor MIL off, monitors incomplete after clear %s", hex(rp1).c_str());
  sim.settings.quickTrips = false;
  sim.setFault(1, true); sim.setApp(80, t.ms, true); t.advance(6000);
  CHECK(hasCode(codes(t, 7, 0x7E8), P(0x0171)), "trip 1: P0171 pending");
  CHECK(!hasCode(codes(t, 3, 0x7E8), P(0x0171)), "trip 1: not confirmed yet");
  rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && !(rp1[2] & 0x80), "trip 1: MIL still off");
  sim.stall(); t.advance(100); sim.start(t.ms); t.advance(7000);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x0171)), "trip 2: P0171 confirmed");
  CHECK(hasCode(codes(t, 0x0A, 0x7E8), P(0x0171)), "trip 2: P0171 permanent");
  rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && (rp1[2] & 0x80), "trip 2: MIL on with confirmed");
  sim.setFault(1, false); sim.setApp(10, t.ms, true);
  t.one(0x7DF, {0x04}, 0x7E8);
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x1000)), "raptor P1000 resets on repair clear");
  sim.setEct(90); sim.setFuel(50); sim.setVss(60); sim.settings.driveCycleSec = 60;
  t.advance(65000);
  CHECK(!hasCode(codes(t, 3, 0x7E8), P(0x1000)), "raptor P1000 clears after clean drive cycle");
  rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && rp1[5] == 0, "raptor monitors complete %s", hex(rp1).c_str());
  // Monitor blocking (Greg, Dec 20, 2026): P0299 pending blocks CCM
  // and catalyst, fuel system and EVAP still complete at 50% fuel.
  // P0171/P0174 block fuel system and catalyst. EVAP needs 15-85%.
  sim.setFault(0, true); sim.setApp(80, t.ms, true); t.advance(6000);
  CHECK(hasCode(codes(t, 7, 0x7E8), P(0x0299)), "P0299 pending again");
  t.one(0x7DF, {0x04}, 0x7E8);   // clear: monitors incomplete, P1000
  t.advance(6000);               // fault re-pends during the drive
  sim.setVss(60); t.advance(65000);
  rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && (rp1[3] & 0x40), "P0299 blocks CCM %s", hex(rp1).c_str());
  CHECK(rp1.size() == 6 && (rp1[5] & 0x01), "P0299 blocks catalyst");
  CHECK(rp1.size() == 6 && !(rp1[3] & 0x20), "P0299 leaves fuel system to complete");
  CHECK(rp1.size() == 6 && !(rp1[5] & 0x04), "EVAP completes at 50%% fuel, no EVAP code");
  sim.setFault(0, false); sim.setFault(1, true);
  t.one(0x7DF, {0x04}, 0x7E8); t.advance(71000);
  rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && (rp1[3] & 0x20), "lean blocks fuel system %s", hex(rp1).c_str());
  CHECK(rp1.size() == 6 && (rp1[5] & 0x01), "lean blocks catalyst");
  sim.setFault(1, false); sim.setFuel(10);
  t.one(0x7DF, {0x04}, 0x7E8); t.advance(65000);
  rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && (rp1[5] & 0x04), "EVAP held incomplete at 10%% fuel");
  CHECK(hasCode(codes(t, 3, 0x7E8), P(0x1000)),
        "P1000 stays while EVAP incomplete, time alone does not clear it");
  sim.setFuel(50); t.advance(10000);
  rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && !(rp1[5] & 0x04), "EVAP completes once fuel in 15-85%%");
  CHECK(!hasCode(codes(t, 3, 0x7E8), P(0x1000)), "P1000 clears once monitors complete");
  // Per-code permanent gating (Greg, Dec 20, 2026): P0299 repaired
  // but lean fault still on holds catalyst incomplete, so permanent
  // P0299 must NOT erase on drive time alone. Repair lean, clear,
  // drive: monitors complete and both permanents erase.
  sim.settings.quickTrips = true;
  sim.setFault(0, true); sim.setFault(1, true); sim.setApp(80, t.ms, true);
  t.advance(11000);
  CHECK(hasCode(codes(t, 0x0A, 0x7E8), P(0x0299)), "permanent P0299 set again");
  t.one(0x7DF, {0x04}, 0x7E8);
  sim.setFault(0, false);   // P0299 repaired, lean still on
  t.advance(71000);
  rp1 = t.one(0x7DF, {1, 1}, 0x7E8);
  CHECK(rp1.size() == 6 && (rp1[5] & 0x01), "catalyst still incomplete, lean on");
  CHECK(hasCode(codes(t, 0x0A, 0x7E8), P(0x0299)),
        "permanent P0299 held: its catalyst monitor never completed");
  sim.setFault(1, false); sim.setApp(10, t.ms, true);
  t.one(0x7DF, {0x04}, 0x7E8); t.advance(65000);
  CHECK(!hasCode(codes(t, 0x0A, 0x7E8), P(0x0299)),
        "permanent P0299 erases once CCM + catalyst complete");
  CHECK(!hasCode(codes(t, 0x0A, 0x7E8), P(0x0171)),
        "permanent P0171 erases once fuel + catalyst complete");
}

static void testIsoTpBlock() {
  // BS = 1: tester must send a flow control after every CF.
  Simulator sim; sim.setTx(txHook, nullptr);
  sim.loadProfile(0, 0);
  bus.clear();
  CanFrame f; f.id = 0x7E0; f.dlc = 8; memset(f.data, 0x55, 8);
  f.data[0] = 2; f.data[1] = 0x09; f.data[2] = 0x02;
  uint64_t us = 1000;
  sim.onFrame(f, us);
  // First frame is held for the staggered P2 response delay (10 ms for
  // module 0); poll past it before expecting the FF on the bus.
  CHECK(bus.empty(), "FF held for P2 delay, got %zu", bus.size());
  for (int i = 0; i < 20; i++) { us += 1000; sim.poll(us); }
  CHECK(bus.size() == 1 && bus[0].data[0] == 0x10 && bus[0].data[1] == 20, "FF len 20");
  CanFrame fc; fc.id = 0x7E0; memset(fc.data, 0, 8); fc.data[0] = 0x30; fc.data[1] = 1; fc.data[2] = 5;
  sim.onFrame(fc, us);
  for (int i = 0; i < 20; i++) { us += 1000; sim.poll(us); }
  CHECK(bus.size() == 2, "one CF per block, got %zu", bus.size());
  sim.onFrame(fc, us);
  for (int i = 0; i < 20; i++) { us += 1000; sim.poll(us); }
  CHECK(bus.size() == 3 && bus[2].data[0] == 0x22, "second block CF 22");
  // No flow control: session abandons after N_Bs
  bus.clear();
  sim.onFrame(f, us);
  for (int i = 0; i < 1200; i++) { us += 1000; sim.poll(us); }
  CHECK(bus.size() == 1, "no CFs without flow control");
}

int main() {
  testEncoders();
  testVersa();
  testVersaP0340();
  testImpala();
  testSierra();
  testGlitch();
  testRaptor();
  testIsoTpBlock();
  printf("%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
