// web.cpp - instructor page on the simulator's own access point.
//
// The box runs its own WPA2 network (the school network blocks device-to-
// device traffic), so join OBD-SIM-<station> and any address opens the page
// (a DNS catch-all answers every name with 192.168.4.1). The page is plain
// HTML + JS embedded below, no internet needed. The page polls /api/status
// twice a second and posts commands to /api/cmd. Nothing here touches the
// Simulator directly except the glitch-frame read under g_simMux.
#include <Arduino.h>
#include <DNSServer.h>
#include <WebServer.h>
#include <WiFi.h>

#include "shared.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.example.h"
#endif

using namespace obdsim;

static WebServer server(80);
static DNSServer dns;

extern const char INDEX_HTML[];   // web_page.cpp

static void sendJson(const String& s) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

static String codeArr(const uint16_t* c, uint8_t n) {
  String s = "[";
  char b[6];
  for (uint8_t i = 0; i < n; i++) {
    dtcToString(c[i], b);
    if (i) s += ',';
    s += '"'; s += b; s += '"';
  }
  return s + "]";
}

static String jsonEsc(const char* t) {
  String s;
  for (; *t; t++) {
    if (*t == '"' || *t == '\\') s += '\\';
    s += *t;
  }
  return s;
}

static void handleProfiles() {
  String s = "[";
  for (uint8_t i = 0; i < profileCount(); i++) {
    const Profile* p = profileAt(i);
    if (i) s += ',';
    s += "{\"slot\":" + String(i) + ",\"label\":\"" + jsonEsc(p->label) + "\",\"enabled\":" + (p->enabled ? "true" : "false");
    s += ",\"vin\":\"" + String(p->vin ? p->vin : "") + "\",\"faults\":[";
    for (uint8_t f = 0; f < p->nFaults; f++) {
      if (f) s += ',';
      s += "{\"id\":\"" + jsonEsc(p->faults[f].id) + "\",\"label\":\"" + jsonEsc(p->faults[f].label) +
           "\",\"module\":" + String(p->faults[f].module) + ",\"measured\":" + (p->faults[f].measured ? "true" : "false") + "}";
    }
    s += "]}";
  }
  sendJson(s + "]");
}

static void handleStatus() {
  Status st;
  xSemaphoreTake(g_simMux, portMAX_DELAY);
  st = g_status;
  xSemaphoreGive(g_simMux);
  char b[160];
  String s = "{";
  snprintf(b, sizeof b, "\"slot\":%u,\"changing\":%s,\"changeLeftMs\":%u,\"keyOn\":%s,\"running\":%s,\"cranking\":%s,\"cel\":%s,",
           st.slot, st.changing ? "true" : "false", st.changeLeftMs, st.keyOn ? "true" : "false",
           st.running ? "true" : "false", st.cranking ? "true" : "false", st.cel ? "true" : "false");
  s += b;
  snprintf(b, sizeof b, "\"app\":%.1f,\"vss\":%.1f,\"ectKnob\":%.1f,\"fuel\":%.1f,\"ambient\":%.1f,", st.app, st.vss,
           st.ectKnob, st.fuel, st.ambient);
  s += b;
  snprintf(b, sizeof b, "\"rpm\":%.0f,\"ect\":%.1f,\"map\":%.1f,\"maf\":%.2f,\"o2\":%.3f,\"stft\":%.1f,\"load\":%.1f,", st.rpm,
           st.ect, st.mapKpa, st.mafGs, st.o2v, st.stft, st.loadPct);
  s += b;
  snprintf(b, sizeof b, "\"volt\":%.2f,\"boost\":%.1f,\"diesel\":%s,\"glow\":%s,\"dc\":%.2f,\"perm\":%.2f,", st.moduleV,
           st.boostKpa, st.diesel ? "true" : "false", st.glowLamp ? "true" : "false", st.dcProgress, st.permProgress);
  s += b;
  snprintf(b, sizeof b, "\"glitch\":{\"mode\":%u,\"playing\":%s,\"idx\":%u,\"count\":%u},", st.glitchMode,
           st.glitchPlaying ? "true" : "false", st.glitchIdx, st.glitchCount);
  s += b;
  snprintf(b, sizeof b, "\"settings\":{\"driveCycleSec\":%u,\"quickTrips\":%s,\"keyOffSilent\":%s,\"pin16OffSec\":%u,\"glitchRate\":%.1f},",
           st.settings.driveCycleSec, st.settings.quickTrips ? "true" : "false",
           st.settings.keyOffSilent ? "true" : "false", st.settings.pin16OffSec, st.settings.glitchRatePerMin);
  s += b;
  snprintf(b, sizeof b, "\"bus\":{\"rx\":%lu,\"tx\":%lu,\"errors\":%lu,\"busOff\":%s},", (unsigned long)st.rx,
           (unsigned long)st.tx, (unsigned long)st.busErrors, st.busOff ? "true" : "false");
  s += b;
  s += "\"modules\":[";
  for (uint8_t i = 0; i < st.nModules; i++) {
    const ModuleStatus& m = st.mod[i];
    char ff[6] = "";
    if (m.ffValid) dtcToString(m.ffDtc, ff);
    snprintf(b, sizeof b, "%s{\"name\":\"%s\",\"id\":\"%03X\",\"online\":%s,\"mil\":%s,\"pid01\":\"%02X %02X %02X %02X\",\"ff\":\"%s\",",
             i ? "," : "", m.acronym, m.respId, m.online ? "true" : "false", m.mil ? "true" : "false", m.pid01[0],
             m.pid01[1], m.pid01[2], m.pid01[3], ff);
    s += b;
    s += "\"pending\":" + codeArr(m.pend, m.nPend) + ",\"current\":" + codeArr(m.conf, m.nConf) +
         ",\"permanent\":" + codeArr(m.perm, m.nPerm) + "}";
  }
  s += "],\"faults\":[";
  for (uint8_t i = 0; i < st.nFaults; i++) {
    snprintf(b, sizeof b, "%s{\"on\":%s,\"trig\":%u}", i ? "," : "", st.fault[i].active ? "true" : "false", st.fault[i].triggers);
    s += b;
  }
  s += "]}";
  sendJson(s);
}

// One glitch-buffer frame, for the frame-by-frame view.
static void handleFrame() {
  int i = server.arg("i").toInt();
  LiveState f;
  bool ok = false;
  xSemaphoreTake(g_simMux, portMAX_DELAY);
  const LiveState* p = g_sim.glitchFrame((uint16_t)i);
  if (p) { f = *p; ok = true; }
  xSemaphoreGive(g_simMux);
  if (!ok) { server.send(404, "application/json", "{}"); return; }
  char b[200];
  snprintf(b, sizeof b, "{\"i\":%d,\"t\":%.2f,\"rpm\":%.0f,\"ect\":%.1f,\"vss\":%.0f,\"maf\":%.2f,\"o2\":%.3f,\"tp\":%.1f}", i,
           i * (kGlitchFrameMs / 1000.0f), f.rpm, f.ectC, f.vssKph, f.mafGs, f.o2v[0], f.tpAbsPct);
  sendJson(b);
}

static void handleCmd() {
  String t = server.arg("t");
  int32_t a = server.arg("a").toInt(), b = server.arg("b").toInt();
  float f = server.arg("f").toFloat();
  static const struct { const char* n; CmdType c; } map[] = {
      {"profile", CmdType::SelectProfile}, {"key", CmdType::Key},       {"start", CmdType::Start},
      {"stall", CmdType::Stall},           {"app", CmdType::App},       {"vss", CmdType::Vss},
      {"ect", CmdType::Ect},               {"fuel", CmdType::Fuel},     {"ambient", CmdType::Ambient},
      {"fault", CmdType::Fault},           {"clear", CmdType::Clear},   {"gmode", CmdType::GlitchMode},
      {"gplay", CmdType::GlitchPlay},      {"gstep", CmdType::GlitchStep}, {"gseek", CmdType::GlitchSeek},
      {"set", CmdType::Setting},
  };
  for (auto& m : map) {
    if (t == m.n) {
      postCmd(m.c, a, b, f);
      server.send(204);
      return;
    }
  }
  server.send(400, "text/plain", "unknown command");
}

void webBegin() {
  char ssid[33];
  snprintf(ssid, sizeof ssid, "%s-%d", SIM_AP_SSID_PREFIX, SIM_STATION);
  WiFi.mode(WIFI_AP);
  // Each box on its own channel (1, 6, 11) so a room of them doesn't collide.
  static const uint8_t ch[] = {1, 6, 11};
  WiFi.softAP(ssid, SIM_AP_PASSWORD, ch[(SIM_STATION - 1) % 3], 0, 4);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // a classroom, not a parking lot; also eases the 3.3 V rail
  dns.start(53, "*", WiFi.softAPIP());

  server.on("/", [] { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/api/profiles", handleProfiles);
  server.on("/api/status", handleStatus);
  server.on("/api/frame", handleFrame);
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.onNotFound([] {   // captive-portal probes land on the page
    server.sendHeader("Location", "http://192.168.4.1/", true);
    server.send(302, "text/plain", "");
  });
  server.begin();
  Serial.printf("AP %s  http://%s/\n", ssid, WiFi.softAPIP().toString().c_str());
}

void webLoop() {
  dns.processNextRequest();
  server.handleClient();
  delay(2);
}
