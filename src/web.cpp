// web.cpp - instructor page on the simulator's own access point.
//
// The box runs its own WPA2 network (the school network blocks device-to-
// device traffic), so join OBD-SIM-<station> and any address opens the page
// (a DNS catch-all answers every name with 192.168.4.1). The page is plain
// HTML + JS embedded below, no internet needed. The page polls /api/status
// twice a second and posts commands to /api/cmd. Nothing here touches the
// Simulator directly except the glitch-frame read under g_simMux.
//
// Firmware update: GET http://192.168.4.1/update shows a choose-file form,
// POST to the same address uploads a firmware.bin and restarts the box.
// It is deliberately not linked from the instructor page. Anyone who can
// join the access point can flash the box, so keep the AP password to
// the instructor. The first flash with this code, and any flash that
// changes the partition scheme, must still be done by USB.
//
// Stay-connected probe replies: phones probe for internet when they join
// a Wi-Fi network, and Android in particular will ditch a network with
// no internet and switch back to mobile data or a known network. The
// box has no internet, so the known probe paths below answer with the
// exact success reply each system expects. The phone then stays on the
// box. The trade-off is the phone thinks it has internet through the
// box, so other apps will stall while it is connected. That is the
// right trade for an instructor phone during a lesson.
//
// Onboard RGB LED: access-point client indicator. Amber blink while
// the AP is up with nobody joined, solid green while at least one
// client is connected. See PIN_RGB_LED_A/B in pins.h for why both
// candidate data pins are driven.
#include <Arduino.h>
#include <DNSServer.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>

#include "pins.h"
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
  char b[512];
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
  // CAN diagnostics: rx is OBD frames after the ID filter, rxAll is
  // every frame TWAI received. twaiState 255 means the driver did not
  // report a state, which with twaiRunning false means it never started.
  char lastData[32] = "";
  for (uint8_t i = 0; i < st.lastRxDlc && i < 8; i++) {
    char hex[4];
    snprintf(hex, sizeof hex, "%s%02X", i ? " " : "", st.lastRxData[i]);
    strncat(lastData, hex, sizeof lastData - strlen(lastData) - 1);
  }
  char last08Data[32] = "";
  for (uint8_t i = 0; i < st.last08Dlc && i < 8; i++) {
    char hex[4];
    snprintf(hex, sizeof hex, "%s%02X", i ? " " : "", st.last08Data[i]);
    strncat(last08Data, hex, sizeof last08Data - strlen(last08Data) - 1);
  }
  char lastTxData[32] = "";
  for (uint8_t i = 0; i < st.lastTxDlc && i < 8; i++) {
    char hex[4];
    snprintf(hex, sizeof hex, "%s%02X", i ? " " : "", st.lastTxData[i]);
    strncat(lastTxData, hex, sizeof lastTxData - strlen(lastTxData) - 1);
  }
  snprintf(b, sizeof b,
           "\"bus\":{\"rx\":%lu,\"tx\":%lu,\"errors\":%lu,\"busOff\":%s,\"rxAll\":%lu,"
           "\"twaiRunning\":%s,\"twaiState\":%u,\"twaiStartErr\":%ld,\"twaiAttempts\":%lu,"
           "\"txErrCnt\":%lu,\"rxErrCnt\":%lu,\"busErrCnt\":%lu,\"rxMissed\":%lu,\"txFailed\":%lu,"
           "\"lastId\":%lu,\"lastExtd\":%s,\"lastRtr\":%s,\"lastDlc\":%u,\"lastData\":\"%s\","
           "\"lastTxId\":%lu,\"lastTxDlc\":%u,\"lastTxOk\":%s,\"lastTxData\":\"%s\","
           "\"last08Id\":%lu,\"last08Dlc\":%u,\"last08Data\":\"%s\"},",
           (unsigned long)st.rx, (unsigned long)st.tx, (unsigned long)st.busErrors,
           st.busOff ? "true" : "false", (unsigned long)st.rxAll,
           st.twaiRunning ? "true" : "false", (unsigned)st.twaiState, (long)st.twaiStartErr,
           (unsigned long)st.twaiAttempts, (unsigned long)st.twaiTxErrCnt,
           (unsigned long)st.twaiRxErrCnt, (unsigned long)st.twaiBusErrCnt,
           (unsigned long)st.twaiRxMissed, (unsigned long)st.twaiTxFailed,
           (unsigned long)st.lastRxId, st.lastRxExtd ? "true" : "false",
           st.lastRxRtr ? "true" : "false", (unsigned)st.lastRxDlc, lastData,
           (unsigned long)st.lastTxId, (unsigned)st.lastTxDlc,
           st.lastTxOk ? "true" : "false", lastTxData,
           (unsigned long)st.last08Id, (unsigned)st.last08Dlc, last08Data);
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
      {"stall", CmdType::Stall}, {"regen", CmdType::Regen},           {"app", CmdType::App},       {"vss", CmdType::Vss},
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

// Firmware update over Wi-Fi: choose-file form at /update, then a
// multipart POST of firmware.bin to the same address. Follows the
// Arduino ESP32 WebUpdate example: Update.begin(UPDATE_SIZE_UNKNOWN),
// write each chunk as it arrives, Update.end(true) at the end, restart
// only if there was no error. A failed update leaves the old firmware
// running. Upload only a firmware.bin built for this board and env
// (default: .pio/build/s3_n16r8/firmware.bin), not the .elf, bootloader
// or partitions file.
static void handleUpdatePage() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html",
              "<!doctype html><html><head><meta charset='utf-8'>"
              "<title>ECU simulator update</title></head><body>"
              "<h2>Firmware update</h2>"
              "<p>Choose the <b>firmware.bin</b> built for this board, then "
              "press Update. The box will restart when it is done. "
              "Do not turn it off while it is updating.</p>"
              "<form method='POST' action='/update' "
              "enctype='multipart/form-data'>"
              "<input type='file' name='firmware' accept='.bin'> "
              "<input type='submit' value='Update'>"
              "</form>"
              "<p><a href='/'>Back to instructor page</a></p>"
              "</body></html>");
}

static void handleUpdateUpload() {
  HTTPUpload& upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    diagLogf("OTA update start: %s\n", upload.filename.c_str());
    postCmd(CmdType::Key, 0);   // key off, network quiet, while flashing
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      diagLogf("OTA update complete: %u bytes\n", upload.totalSize);
    } else {
      Update.printError(Serial);
    }
  }
}

static void handleUpdateDone() {
  bool ok = !Update.hasError();
  server.sendHeader("Connection", "close");
  server.sendHeader("Cache-Control", "no-store");
  if (ok) {
    server.send(200, "text/html",
                "<!doctype html><html><head><meta charset='utf-8'>"
                "<title>Update complete</title></head><body>"
                "<h2>Update complete</h2>"
                "<p>The box is restarting. Rejoin its Wi-Fi network, "
                "then open <a href='/'>the instructor page</a>.</p>"
                "</body></html>");
    delay(500);
    ESP.restart();
  } else {
    server.send(500, "text/html",
                "<!doctype html><html><head><meta charset='utf-8'>"
                "<title>Update failed</title></head><body>"
                "<h2>Update failed</h2>"
                "<p>The old firmware is still running. Check that the "
                "file was a firmware.bin built for this board, then "
                "<a href='/update'>try again</a>, or flash by USB.</p>"
                "</body></html>");
  }
}

// Stay-connected probe replies. Each system probes a known path when it
// joins Wi-Fi and expects an exact success reply; anything else marks
// the network as no-internet or captive-portal, and Android will then
// switch away from it. The DNS catch-all already resolves the probe
// hostnames to this box, so matching the path is enough.
static void handleProbe204() {   // Android / Chrome: /generate_204, /gen_204
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(204, "text/plain", "");
}

static void handleAppleProbe() {   // iOS / macOS captive portal check
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "text/html",
              "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>");
}

static void handleWindowsConnectTest() {   // Windows NCSI
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "text/plain", "Microsoft Connect Test");
}

static void handleWindowsNcsi() {   // older Windows NCSI
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "text/plain", "Microsoft NCSI");
}

static void handleSuccessTxt() {   // Firefox / generic success check
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "text/plain", "success\n");
}

static void handleFirefoxCanonical() {   // Firefox captive portal check
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "text/html",
              "<meta http-equiv=\"refresh\" "
              "content=\"0;url=https://support.mozilla.org/kb/captive-portal\"/>");
}

void webBegin() {
  char ssid[33];
  snprintf(ssid, sizeof ssid, "%s-%d", SIM_AP_SSID_PREFIX, SIM_STATION);
  WiFi.mode(WIFI_AP);
  // Each box on its own channel (1, 6, 11) so a room of them doesn't collide.
  static const uint8_t ch[] = {11, 6, 1}; //Reorder so that station 1 is on channel 11, station 2 on channel 6, station 3 on channel 1, etc.
  WiFi.softAP(ssid, SIM_AP_PASSWORD, ch[(SIM_STATION - 1) % 3], 0, 4);
  WiFi.setSleep(false);   // AP mode, no sleep
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // a classroom, not a parking lot; also eases the 3.3 V rail
  dns.start(53, "*", WiFi.softAPIP());

  server.on("/", [] { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/update", HTTP_GET, handleUpdatePage);
  server.on("/update", HTTP_POST, handleUpdateDone, handleUpdateUpload);
  // Stay-connected probe replies, see handleProbe204 above.
  server.on("/generate_204", HTTP_GET, handleProbe204);
  server.on("/gen_204", HTTP_GET, handleProbe204);
  server.on("/hotspot-detect.html", HTTP_GET, handleAppleProbe);
  server.on("/library/test/success.html", HTTP_GET, handleAppleProbe);
  server.on("/connecttest.txt", HTTP_GET, handleWindowsConnectTest);
  server.on("/ncsi.txt", HTTP_GET, handleWindowsNcsi);
  server.on("/success.txt", HTTP_GET, handleSuccessTxt);
  server.on("/canonical.html", HTTP_GET, handleFirefoxCanonical);
  server.on("/api/profiles", handleProfiles);
  server.on("/api/status", handleStatus);
  server.on("/api/frame", handleFrame);
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.onNotFound([] {   // anything else lands on the instructor page
    server.sendHeader("Location", "http://192.168.4.1/", true);
    server.send(302, "text/plain", "");
  });
  server.begin();
  diagLogf("AP %s  http://%s/\n", ssid, WiFi.softAPIP().toString().c_str());
}

// Access-point client indicator on the onboard RGB LED. Polled from
// webLoop, written only when the displayed state changes so the LED
// data line is not being hammered.
static void updateApLed() {
  static uint32_t lastPoll = 0;
  static int lastState = -1;
  uint32_t now = millis();
  if (now - lastPoll < 250) return;
  lastPoll = now;
  int clients = WiFi.softAPgetStationNum();
  // 0 = nobody joined, amber blink 1 s on / 1 s off; 1 = joined, solid
  // green. The blink phases are separate states so the write happens
  // on each phase change.
  int state = clients > 0 ? 2 : ((now / 1000) % 2 == 0 ? 0 : 1);
  if (state == lastState) return;
  lastState = state;
  // Brightness 96/255: the first build used 24 and Greg could not see
  // it in room light (Dec 20, 2026). Still well under full blast.
  uint8_t r = state == 0 ? 96 : 0;
  uint8_t g = state == 0 ? 48 : state == 2 ? 96 : 0;
  neopixelWrite(PIN_RGB_LED_A, r, g, 0);
  neopixelWrite(PIN_RGB_LED_B, r, g, 0);
}

void webLoop() {
  dns.processNextRequest();
  server.handleClient();
  updateApLed();
  delay(2);
}
