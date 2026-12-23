// main.cpp - ECU simulator firmware, ESP32-S3.
//
// Core 1, CAN task (priority 20): TWAI receive -> Simulator::onFrame, ISO-TP
//   consecutive frames, model tick every 10 ms, command queue, vehicle-change
//   state machine, status snapshot every 100 ms. It never waits on Wi-Fi.
// Core 0, UI task (priority 5): encoders (PCNT hardware decode), run button,
//   CEL and run-state LEDs, 20x4 LCD.
// Core 0, Arduino loop(): DNS catch-all + web server (web.cpp).
#include <Arduino.h>
#include <ESP32Encoder.h>
#include <LiquidCrystal_I2C.h>
#include <Wire.h>
#include <driver/twai.h>
#include <esp_timer.h>

#include "pins.h"
#include "shared.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "include/secrets.h missing: building with the example placeholder password"
#include "secrets.example.h"
#endif

using namespace obdsim;

QueueHandle_t g_cmdQ;
SemaphoreHandle_t g_simMux;
Status g_status;
Simulator g_sim;
bool g_placeholderPassword = false;

static LiquidCrystal_I2C lcd(LCD_ADDR, 20, 4);
static ESP32Encoder encProf, encEct, encApp, encVss;

void diagLogf(const char* fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  Serial.print(buf);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial0.print(buf);   // UART0 via the bridge port, e.g. COM5 CH343
#endif
}

// Most EC11s: 20 detents, 20 pulses/rev -> 4 quadrature counts per click.
// Spin one click at a time and watch Serial; set 2 if every click moves two.
constexpr int COUNTS_PER_DETENT = 4;

// ============================================================== TWAI =======
// CAN diagnostics (Dec 14, 2026): a scan tool would not communicate even
// though a clean 0-3.3 V signal was present on the ESP RX pin (GPIO 5),
// recessive high, with TX sitting at 3.3 V, and the instructor page
// showed rx, tx, and errors all zero. That page only counted OBD frames
// after the ID filter and never said whether TWAI was running at all,
// so a failed TWAI start, a failed restart after a vehicle change, and
// frames discarded by the ID filter all looked identical. The counters
// below are published in the status snapshot and shown on the
// instructor page; twaiStart also logs its result to Serial, and the
// CAN task retries a failed start every 2 s while no vehicle change is
// in progress, instead of leaving CAN dead until the next reboot.
static bool g_twaiRunning = false;
static uint32_t g_busErrors = 0;
static bool g_busOff = false;
static uint32_t g_rxAll = 0;             // every frame received, before the ID filter
static uint32_t g_lastRxId = 0;
static uint8_t g_lastRxDlc = 0;
static bool g_lastRxExtd = false, g_lastRxRtr = false;
static uint8_t g_lastRxData[8] = {};
static uint32_t g_last08Id = 0; static uint8_t g_last08Dlc = 0;
static uint8_t g_last08Data[8] = {};   // last Mode 08 request (Dec 22, 2026)
static int32_t g_twaiStartErr = -1;      // esp_err_t of last attempt; -1 = not attempted yet
static uint32_t g_twaiAttempts = 0;

static bool twaiStart() {
  g_twaiAttempts++;
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 32;
  g.tx_queue_len = 32;
  // Do not set ESP_INTR_FLAG_IRAM here. Placing the TWAI ISR in IRAM
  // also requires CONFIG_TWAI_ISR_IN_IRAM in sdkconfig, which the
  // Arduino / pioarduino prebuilt config does not enable. With the
  // IRAM flag set anyway, twai_driver_install returns
  // ESP_ERR_INVALID_ARG (258) and CAN never starts: that is exactly
  // what the instructor page showed on Dec 14, 2026, TWAI NOT RUNNING,
  // startErr 258, attempts climbing, with a clean signal on GPIO 5.
  g.intr_flags = ESP_INTR_FLAG_LEVEL1;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();   // 0x7DF + 0x7E0-0x7E7; filtered in software
  esp_err_t err = twai_driver_install(&g, &t, &f);
  if (err != ESP_OK) {
    g_twaiStartErr = (int32_t)err;
    g_twaiRunning = false;
    diagLogf("[CAN] twaiStart attempt %lu: driver_install failed %d (%s), TX GPIO %u RX GPIO %u\n",
                  (unsigned long)g_twaiAttempts, (int)err, esp_err_to_name(err), (unsigned)PIN_CAN_TX, (unsigned)PIN_CAN_RX);
    return false;
  }
  err = twai_start();
  if (err != ESP_OK) {
    g_twaiStartErr = (int32_t)err;
    g_twaiRunning = false;
    diagLogf("[CAN] twaiStart attempt %lu: twai_start failed %d (%s)\n",
                  (unsigned long)g_twaiAttempts, (int)err, esp_err_to_name(err));
    twai_driver_uninstall();
    return false;
  }
  esp_err_t alertErr = twai_reconfigure_alerts(TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_BUS_ERROR, nullptr);
  if (alertErr != ESP_OK) {
    // Not fatal: frames still flow, but bus-off recovery alerts will not
    // arrive. Record it so the instructor page shows something is off.
    diagLogf("[CAN] twaiStart attempt %lu: reconfigure_alerts failed %d (%s), continuing without alerts\n",
                  (unsigned long)g_twaiAttempts, (int)alertErr, esp_err_to_name(alertErr));
  }
  g_twaiStartErr = (int32_t)alertErr;
  g_twaiRunning = true;
  g_busOff = false;
  diagLogf("[CAN] twaiStart attempt %lu: running, 500 kbps normal mode, TX GPIO %u RX GPIO %u\n",
                (unsigned long)g_twaiAttempts, (unsigned)PIN_CAN_TX, (unsigned)PIN_CAN_RX);
  return true;
}

// Stop and uninstall: the transceiver's TX sits recessive, as if the ECU
// were unplugged. No ACKs either, so the tool sees a dead bus.
static void twaiStop() {
  if (!g_twaiRunning) return;
  twai_stop();
  twai_driver_uninstall();
  g_twaiRunning = false;
  diagLogf("[CAN] TWAI stopped and uninstalled\n");
}

static uint32_t g_lastTxId = 0;
static uint8_t g_lastTxDlc = 0;
static bool g_lastTxOk = false;
static uint8_t g_lastTxData[8] = {};
static uint32_t g_txAttempts = 0;

static bool canTx(const CanFrame& f, void*) {
  bool ok = false;
  esp_err_t err = ESP_ERR_INVALID_STATE;
  if (g_twaiRunning && !g_busOff) {
    twai_message_t m = {};
    m.identifier = f.id;
    m.data_length_code = f.dlc;
    memcpy(m.data, f.data, 8);
    err = twai_transmit(&m, 0);   // never block the CAN task
    ok = (err == ESP_OK);
  }
  // TX logging, Dec 14, 2026: record and log every response frame the
  // simulator tries to send, so the actual bytes and whether TWAI
  // accepted them are visible on Serial and the instructor page, not
  // just a tx count. Log the first 50, any ID change, any failure,
  // and every 100th after that, so live-data polling does not flood
  // the serial port.
  bool idChanged = (f.id != g_lastTxId);
  g_txAttempts++;
  g_lastTxId = f.id;
  g_lastTxDlc = f.dlc;
  g_lastTxOk = ok;
  memcpy(g_lastTxData, f.data, sizeof g_lastTxData);
  if (g_txAttempts <= 50 || idChanged || !ok || g_txAttempts % 100 == 0) {
    diagLogf("[CAN] tx %lu id %03lX dlc %u data %02X %02X %02X %02X %02X %02X %02X %02X %s\n",
                  (unsigned long)g_txAttempts, (unsigned long)f.id, (unsigned)f.dlc,
                  f.data[0], f.data[1], f.data[2], f.data[3],
                  f.data[4], f.data[5], f.data[6], f.data[7],
                  ok ? "queued" : esp_err_to_name(err));
  }
  return ok;
}

static void* psAlloc(size_t n) {
  void* p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p ? p : malloc(n);
}

// ============================================================== CAN task ===
enum class ChangeState : uint8_t { Idle, PowerOff };
static ChangeState g_change = ChangeState::Idle;
static uint32_t g_changeUntil = 0;
static uint8_t g_pendingSlot = 0;

static void beginVehicleChange(uint8_t slot) {
  const Profile* p = profileAt(slot);
  if (!p || !p->enabled) return;
  twaiStop();
  digitalWrite(PIN_DLC16, LOW);   // tool loses power, like being unplugged
  g_pendingSlot = slot;
  g_changeUntil = millis() + g_sim.settings.pin16OffSec * 1000u;
  g_change = ChangeState::PowerOff;
}

static void handleCmd(const Cmd& c, uint32_t now) {
  switch (c.type) {
    case CmdType::SelectProfile: beginVehicleChange((uint8_t)c.a); break;
    case CmdType::Key: g_sim.setKey(c.a != 0, now); break;
    case CmdType::Start: g_sim.start(now); break;
    case CmdType::Stall: g_sim.stall(); break;
    case CmdType::App: g_sim.setApp(c.f, now, c.a != 0); break;
    case CmdType::Vss: g_sim.setVss(c.f); break;
    case CmdType::Ect: g_sim.setEct(c.f); break;
    case CmdType::Fuel: g_sim.setFuel(c.f); break;
    case CmdType::Ambient: g_sim.setAmbient(c.f); break;
    case CmdType::Fault: g_sim.setFault((uint8_t)c.a, c.b != 0); break;
    case CmdType::Regen: g_sim.requestRegen(); break;
    case CmdType::Clear: g_sim.clearCodes(c.a == 255 ? -1 : c.a); break;
    case CmdType::GlitchMode: g_sim.setGlitchMode((GlitchMode)c.a, now); break;
    case CmdType::GlitchPlay: g_sim.glitchPlay(c.a != 0); break;
    case CmdType::GlitchStep: g_sim.glitchStep(c.a); break;
    case CmdType::GlitchSeek: g_sim.glitchSeek((uint16_t)c.a); break;
    case CmdType::Setting: {
      Settings& s = g_sim.settings;
      switch (c.a) {
        case SET_DRIVE_CYCLE: s.driveCycleSec = (uint16_t)constrain((int)c.f, 30, 1800); break;
        case SET_QUICK_TRIPS: s.quickTrips = c.f != 0; break;
        case SET_KEYOFF_SILENT: s.keyOffSilent = c.f != 0; break;
        case SET_PIN16_OFF: s.pin16OffSec = (uint8_t)constrain((int)c.f, 1, 15); break;
        case SET_GLITCH_RATE: s.glitchRatePerMin = constrain(c.f, 0.5f, 30.0f); break;
      }
      break;
    }
  }
}

static void publishStatus() {
  Status s = {};
  const Profile* p = g_sim.profile();
  s.slot = g_change == ChangeState::PowerOff ? g_pendingSlot : g_sim.slot();
  s.changing = g_change != ChangeState::Idle;
  s.changeLeftMs = s.changing ? (uint16_t)min<int32_t>(60000, (int32_t)(g_changeUntil - millis())) : 0;
  const LiveState& v = g_sim.served();
  s.keyOn = g_sim.live().keyOn;
  s.running = g_sim.live().running;
  s.cranking = g_sim.cranking();
  s.cel = g_sim.celLamp();
  s.stallWarn = g_sim.stallWarning();
  s.app = g_sim.appKnob(); s.vss = g_sim.vssKnob(); s.ectKnob = g_sim.ectKnob();
  s.fuel = g_sim.fuelKnob(); s.ambient = g_sim.ambientKnob();
  s.rpm = v.rpm; s.ect = v.ectC; s.mapKpa = v.mapKpa; s.mafGs = v.mafGs; s.o2v = v.o2v[0];
  s.stft = v.stft[0]; s.loadPct = v.loadPct; s.moduleV = v.moduleV; s.boostKpa = v.boostActKpa;
  s.diesel = p && p->diesel; s.glowLamp = v.glowLamp;
  s.regenActive = g_sim.regenActive(); s.regenSecLeft = g_sim.regenSecLeft();
  s.sootPct = g_sim.sootPct();
  if (p) {
    s.nModules = p->nModules;
    for (uint8_t i = 0; i < p->nModules; i++) {
      ModuleStatus& m = s.mod[i];
      const ModuleRt& r = g_sim.moduleRt(i);
      strncpy(m.acronym, p->modules[i].acronym, 5);
      m.respId = p->modules[i].respId;
      m.online = g_sim.moduleOnline(i) && !s.changing;
      m.mil = g_sim.milOn(i);
      g_sim.pid01Bytes(i, m.pid01);
      m.nPend = r.pending.n; m.nConf = r.confirmed.n; m.nPerm = r.permanent.n;
      for (uint8_t k = 0; k < r.pending.n; k++) m.pend[k] = r.pending.e[k].code;
      for (uint8_t k = 0; k < r.confirmed.n; k++) m.conf[k] = r.confirmed.e[k].code;
      for (uint8_t k = 0; k < r.permanent.n; k++) m.perm[k] = r.permanent.e[k].code;
      m.ffValid = r.ffValid; m.ffDtc = r.ffDtc;
    }
    s.nFaults = p->nFaults;
    for (uint8_t i = 0; i < p->nFaults; i++) {
      s.fault[i].active = g_sim.faultRt(i).active;
      s.fault[i].triggers = g_sim.faultRt(i).triggers;
    }
  }
  s.dcProgress = g_sim.driveCycleProgress();
  s.permProgress = g_sim.permCycleProgress();
  s.glitchMode = (uint8_t)g_sim.glitchMode();
  s.glitchPlaying = g_sim.glitchPlaying();
  s.glitchIdx = g_sim.glitchIndex();
  s.glitchCount = g_sim.glitchCount();
  s.settings = g_sim.settings;
  s.rx = g_sim.rxCount(); s.tx = g_sim.txCount();
  s.busErrors = g_busErrors; s.busOff = g_busOff;
  s.rxAll = g_rxAll;
  s.lastRxId = g_lastRxId; s.lastRxDlc = g_lastRxDlc;
  s.lastRxExtd = g_lastRxExtd; s.lastRxRtr = g_lastRxRtr;
  memcpy(s.lastRxData, g_lastRxData, sizeof s.lastRxData);
  s.last08Id = g_last08Id; s.last08Dlc = g_last08Dlc;
  memcpy(s.last08Data, g_last08Data, sizeof s.last08Data);
  s.twaiRunning = g_twaiRunning;
  s.twaiStartErr = g_twaiStartErr;
  s.twaiAttempts = g_twaiAttempts;
  s.lastTxId = g_lastTxId; s.lastTxDlc = g_lastTxDlc; s.lastTxOk = g_lastTxOk;
  memcpy(s.lastTxData, g_lastTxData, sizeof s.lastTxData);
  s.twaiState = 255;   // unknown until the driver reports a state
  s.twaiTxErrCnt = s.twaiRxErrCnt = s.twaiBusErrCnt = s.twaiRxMissed = s.twaiTxFailed = 0;
  if (g_twaiRunning) {
    twai_status_info_t info;
    if (twai_get_status_info(&info) == ESP_OK) {
      s.twaiState = (uint8_t)info.state;
      s.twaiTxErrCnt = info.tx_error_counter;
      s.twaiRxErrCnt = info.rx_error_counter;
      s.twaiBusErrCnt = info.bus_error_count;
      s.twaiRxMissed = info.rx_missed_count;
      s.twaiTxFailed = info.tx_failed_count;
    }
  }
  xSemaphoreTake(g_simMux, portMAX_DELAY);
  g_status = s;
  xSemaphoreGive(g_simMux);
}

static void canTask(void*) {
  uint32_t lastTick = 0, lastPub = 0, lastTwaiRetry = 0;
  for (;;) {
    // 1. receive (1 ms timeout keeps ISO-TP CF pacing and the tick on time)
    twai_message_t m;
    if (g_twaiRunning && twai_receive(&m, pdMS_TO_TICKS(1)) == ESP_OK) {
      // Diagnostics first: count and remember every frame, before the
      // OBD ID filter below discards anything. rxAll climbing while rx
      // stays at zero means the tool is polling with IDs this simulator
      // does not answer, for example 29-bit functional addressing.
      bool idChanged = (m.identifier != g_lastRxId) || ((bool)m.extd != g_lastRxExtd);
      g_rxAll++;
      g_lastRxId = m.identifier;
      g_lastRxDlc = m.data_length_code;
      g_lastRxExtd = m.extd;
      g_lastRxRtr = m.rtr;
      memset(g_lastRxData, 0, sizeof g_lastRxData);
      memcpy(g_lastRxData, m.data, min<uint8_t>(8, m.data_length_code));
      if (m.data_length_code >= 2 && m.data[1] == 0x08) {
        g_last08Id = m.identifier; g_last08Dlc = m.data_length_code;
        memset(g_last08Data, 0, sizeof g_last08Data);
        memcpy(g_last08Data, m.data, min<uint8_t>(8, m.data_length_code));
        diagLogf("[CAN] Mode 08 request id %lX data %02X %02X %02X %02X\n",
                 (unsigned long)m.identifier, m.data[0], m.data[1], m.data[2], m.data[3]);
      }
      if (g_rxAll <= 20 || idChanged) {
        diagLogf("[CAN] rxAll %lu id %s%lX dlc %u data %02X %02X %02X %02X %02X %02X %02X %02X\n",
                      (unsigned long)g_rxAll, m.extd ? "ext " : "", (unsigned long)m.identifier,
                      (unsigned)m.data_length_code, m.data[0], m.data[1], m.data[2], m.data[3],
                      m.data[4], m.data[5], m.data[6], m.data[7]);
      }
      if (!m.extd && !m.rtr && (m.identifier == kFunctionalId || (m.identifier >= 0x7E0 && m.identifier <= 0x7E7))) {
        CanFrame f;
        f.id = m.identifier;
        f.dlc = m.data_length_code;
        memset(f.data, 0, 8);
        memcpy(f.data, m.data, min<uint8_t>(8, m.data_length_code));
        g_sim.onFrame(f, esp_timer_get_time());
      }
    } else if (!g_twaiRunning) {
      vTaskDelay(pdMS_TO_TICKS(1));
    }
    g_sim.poll(esp_timer_get_time());

    // 2. bus health: recover from bus-off (tool unplugged mid-frame, wiring fault)
    if (g_twaiRunning) {
      uint32_t alerts;
      if (twai_read_alerts(&alerts, 0) == ESP_OK) {
        if (alerts & TWAI_ALERT_BUS_ERROR) g_busErrors++;
        if (alerts & TWAI_ALERT_BUS_OFF) {
          g_busOff = true;
          diagLogf("[CAN] BUS OFF, initiating recovery\n");
          twai_initiate_recovery();
        }
        if (alerts & TWAI_ALERT_BUS_RECOVERED) {
          g_busOff = false;
          esp_err_t err = twai_start();
          diagLogf("[CAN] bus recovered, twai_start %d (%s)\n", (int)err, esp_err_to_name(err));
        }
      }
    }

    // 3. model + commands every 10 ms
    uint32_t now = millis();
    if (now - lastTick >= 10) {
      lastTick = now;
      Cmd c;
      while (xQueueReceive(g_cmdQ, &c, 0) == pdTRUE) handleCmd(c, now);
      if (g_change == ChangeState::PowerOff && (int32_t)(now - g_changeUntil) >= 0) {
        g_sim.loadProfile(g_pendingSlot, now);
        // New vehicle loads key off, same as boot: the tool powers up
        // on pin 16, the network stays quiet, and the student has to
        // press the run button to KOEO, then again to start. A vehicle
        // change can be started from KOEO or KOER, like pulling the DLC
        // cable with the car still on.
        g_sim.setKey(false, now);
        g_change = ChangeState::Idle;
        digitalWrite(PIN_DLC16, HIGH);
        twaiStart();
      }
      // A failed TWAI start used to leave CAN dead until the next reboot,
      // with nothing on the instructor page to say so. Retry every 2 s
      // while no vehicle change is in progress; attempts and the last
      // error are published in the status snapshot either way.
      if (!g_twaiRunning && g_change == ChangeState::Idle && now - lastTwaiRetry >= 2000) {
        lastTwaiRetry = now;
        diagLogf("[CAN] TWAI not running, retrying start\n");
        twaiStart();
      }
      xSemaphoreTake(g_simMux, portMAX_DELAY);   // frame buffer writes happen in tick()
      g_sim.tick(now);
      xSemaphoreGive(g_simMux);
    }
    if (now - lastPub >= 100) {
      lastPub = now;
      publishStatus();
    }
  }
}

// ============================================================== UI task ====
static int detents(ESP32Encoder& e) {
  int64_t c = e.getCount();
  int d = (int)(c / COUNTS_PER_DETENT);
  if (d) e.setCount(c - (int64_t)d * COUNTS_PER_DETENT);
  return d;
}

struct Debounce {
  uint8_t pin;
  bool state = false;   // true = closed (active low)
  uint32_t since = 0;
  bool update(uint32_t now) {   // returns true on a change
    bool raw = digitalRead(pin) == LOW;
    if (raw == state) { since = now; return false; }
    if (now - since < 30) return false;
    state = raw;
    since = now;
    return true;
  }
};

static void lcdLine(uint8_t row, const char* text) {
  char b[21];
  snprintf(b, sizeof b, "%-20.20s", text);
  lcd.setCursor(0, row);
  lcd.print(b);
}

static void codeSummary(const Status& s, char* out, size_t n) {
  int pend = 0, conf = 0, perm = 0;
  for (uint8_t i = 0; i < s.nModules; i++) { pend += s.mod[i].nPend; conf += s.mod[i].nConf; perm += s.mod[i].nPerm; }
  char base[24];
  snprintf(base, sizeof base, "Pnd%d Cur%d Pmt%d", pend, conf, perm);
  // CEL against the right edge of the 20-char line when it fits.
  if (s.cel && strlen(base) <= 17) snprintf(out, n, "%-17sCEL", base);
  else snprintf(out, n, "%s%s", base, s.cel ? " CEL" : "");
}

static void uiTask(void*) {
  Debounce runBtn{PIN_RUN_BTN}, profBtn{PIN_PROF_BTN};
  bool selecting = false;
  int cursor = 0;
  uint32_t profDownSince = 0; bool profLongFired = false;
  uint32_t lastTurn = 0, lastLcd = 0, warnUntil = g_placeholderPassword ? millis() + 6000 : 0;
  float ect = NAN, app = 0, vss = 0;
  char msg[21] = "";
  uint32_t msgUntil = 0;

  for (;;) {
    uint32_t now = millis();
    Status s;
    xSemaphoreTake(g_simMux, portMAX_DELAY);
    s = g_status;
    xSemaphoreGive(g_simMux);
    if (isnan(ect)) ect = s.ectKnob;

    // Run button: one momentary cycles OFF -> KOEO -> KOER -> OFF.
    // OFF -> KOEO turns the key on. KOEO -> KOER cranks (~0.9 s) then
    // runs. KOER (or cranking) -> OFF turns the key off, which is also
    // how an engine is stalled: key off for a moment, then key on again.
    // The scan tool usually recovers after the ~1 s drop. The teacher
    // web page still has separate Key / Start / Stall controls.
    // Key switch acts on release (Greg, Dec 23, 2026), consistent
    // across vehicles, so a long press can mean something else:
    // at KOER on the diesel it is the fleet customer regen switch.
    // Pass the enable criteria and the regen runs; fail and line 4
    // shows REGEN CNC. Long press anywhere else does nothing.
    static uint32_t runDownSince = 0; static bool runLongFired = false;
    if (runBtn.update(now)) {
      if (runBtn.state) { runDownSince = now; runLongFired = false; }
      else if (!runLongFired) {
        if (!s.keyOn) postCmd(CmdType::Key, 1);
        else if (s.running || s.cranking) postCmd(CmdType::Key, 0);
        else postCmd(CmdType::Start);
      }
    }
    if (runBtn.state && runDownSince && !runLongFired &&
        now - runDownSince >= 1000) {
      runLongFired = true;
      if (s.diesel && s.running) {
        postCmd(CmdType::Regen);
        snprintf(msg, sizeof msg, "REGEN CNC");
        msgUntil = now + 3000;   // overridden by REGEN countdown if accepted
      }
    }

    // ECT: ambient .. 93 C (200 F), 1 C per click
    int d = detents(encEct);
    if (d) { ect = constrain(ect + d, s.ambient, 93.0f); postCmd(CmdType::Ect, 0, 0, ect); }
    // APP: closed to WOT in 10 clicks (~half a turn); springs back in the model
    d = detents(encApp);
    if (d) { app = constrain((s.app > app ? app : s.app) + d * 10.0f, 0.0f, 100.0f); postCmd(CmdType::App, 0, 0, app); }
    else app = s.app;
    // VSS: 0..160 km/h, 4 km/h per click (counts only at KOER, in the model)
    d = detents(encVss);
    if (d) { vss = constrain(vss + d * 4.0f, 0.0f, 160.0f); postCmd(CmdType::Vss, 0, 0, vss); }

    // Profile encoder (Greg, Dec 22, 2026): long press (800 ms) to
    // enter the selection menu, turn to browse, long press again to
    // confirm. Turning or short-pressing outside the menu does
    // nothing, so a bumped knob cannot change vehicles mid-lesson.
    // Five seconds without activity leaves the menu and reverts to
    // the current vehicle untouched, key state and all, because the
    // vehicle never actually changed.
    d = detents(encProf);
    if (d && selecting) {
      cursor = (cursor + d) % profileCount();
      if (cursor < 0) cursor += profileCount();
      lastTurn = now;
    }
    profBtn.update(now);
    if (profBtn.state && !profDownSince) { profDownSince = now; profLongFired = false; }
    if (!profBtn.state) profDownSince = 0;
    if (profBtn.state && profDownSince && !profLongFired &&
        now - profDownSince >= 800) {
      profLongFired = true;
      if (!selecting) {
        selecting = true; cursor = s.slot; lastTurn = now;
      } else {
        const Profile* p = profileAt(cursor);
        if (p && p->enabled) {
          if (cursor != s.slot) postCmd(CmdType::SelectProfile, cursor);
          selecting = false;
        } else {
          snprintf(msg, sizeof msg, "Slot empty: capture");
          msgUntil = now + 2000;
          lastTurn = now;
        }
      }
    }
    if (selecting && now - lastTurn > 5000) selecting = false;

    // Run-state LEDs: three individual LEDs, active-low (anode to
    // 3.3 V, cathode via 330 ohm to the GPIO). LOW = on, HIGH = off.
    // Off = key off, red = KOEO (red during crank too), green = KOER.
    // Both off while a vehicle change is in progress. CEL is a
    // separate yellow LED, also active-low, driven from GPIO 18.
    // Impending idle stall (lean Raptor): red and green flicker back
    // and forth, ~4 Hz, until it stalls to solid red or the student
    // gets on the throttle and saves it.
    bool flickerRed = s.stallWarn && ((now / 250) % 2 == 0);
    bool flickerGreen = s.stallWarn && ((now / 250) % 2 != 0);
    digitalWrite(PIN_RUN_RED, !s.changing && (flickerRed || (s.keyOn && !s.running)) ? LOW : HIGH);
    digitalWrite(PIN_RUN_GREEN, !s.changing && (flickerGreen || (s.keyOn && s.running && !s.stallWarn)) ? LOW : HIGH);
    digitalWrite(PIN_CEL, s.cel && !s.changing ? LOW : HIGH);

    if (now - lastLcd >= 200) {
      lastLcd = now;
      char b[32];
      const Profile* cur = profileAt(s.slot);
      if (warnUntil && now < warnUntil) {
        lcdLine(0, "!! DEFAULT PASSWORD");
        lcdLine(1, "Set include/secrets.h");
        lcdLine(2, "and reflash before");
        lcdLine(3, "class use.");
      } else if (selecting) {
        lcdLine(0, "Select vehicle:");
        for (int r = 0; r < 3; r++) {
          int i = (cursor - 1 + r + profileCount()) % profileCount();
          const Profile* p = profileAt(i);
          snprintf(b, sizeof b, "%c%s", i == cursor ? (char)1 : ' ', p->lcdName);  // char 1 = solid arrowhead
          lcdLine(r + 1, b);
        }
      } else if (s.changing) {
        lcdLine(0, cur ? cur->lcdName : "");
        lcdLine(1, "Changing vehicle...");
        snprintf(b, sizeof b, "DLC pin 16 off %us", (unsigned)((s.changeLeftMs + 999) / 1000));
        lcdLine(2, b);
        lcdLine(3, "");
      } else {
        lcdLine(0, cur ? cur->lcdName : "No profile");
        const char* mode = !s.keyOn ? "KEY OFF" : s.cranking ? "CRANK" : s.stallWarn ? "STALL?" : s.running ? "KOER" : "KOEO";
        // Fixed columns on the 20-char line, one space between each
        // number and its unit, units against the right edge:
        //   KOER   1548 RPM  89 C
        //   KEY OFF   0 RPM  89 C   (mode takes the slack)
        {
          char num[8];
          memset(b, ' ', 20); b[20] = 0;
          memcpy(b, mode, strlen(mode) < 7 ? strlen(mode) : 7);
          snprintf(num, sizeof num, "%4.0f", s.rpm);
          memcpy(b + 7, num, 4); memcpy(b + 12, "RPM", 3);
          snprintf(num, sizeof num, "%3.0f", s.ect);
          memcpy(b + 15, num, 3); b[19] = 'C';
        }
        lcdLine(1, b);
        snprintf(b, sizeof b, "APP%3.0f%% VSS%4.0f km/h", s.app, s.vss);
        lcdLine(2, b);
        if (s.regenActive) {
          snprintf(b, sizeof b, "REGEN %3.0fs soot %3.0f%%", s.regenSecLeft, s.sootPct);
          lcdLine(3, b);
        }
        else if (now < msgUntil) lcdLine(3, msg);
        else if (s.glitchMode == 2) lcdLine(3, s.glitchPlaying ? "Glitch: playing" : "Glitch: paused");
        else { codeSummary(s, b, sizeof b); lcdLine(3, b); }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ============================================================== setup ======
void setup() {
  pinMode(PIN_DLC16, OUTPUT);
  digitalWrite(PIN_DLC16, LOW);   // stays off until a profile is loaded
  pinMode(PIN_CEL, OUTPUT);
  digitalWrite(PIN_CEL, HIGH);   // active-low LEDs: HIGH = off
  pinMode(PIN_RUN_RED, OUTPUT);
  digitalWrite(PIN_RUN_RED, HIGH);
  pinMode(PIN_RUN_GREEN, OUTPUT);
  digitalWrite(PIN_RUN_GREEN, HIGH);
  pinMode(PIN_RUN_BTN, INPUT_PULLUP);
  pinMode(PIN_PROF_BTN, INPUT_PULLUP);
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial0.begin(115200);   // UART0 bridge port, for diagLogf()
#endif

  g_placeholderPassword = strcmp(SIM_AP_PASSWORD, SIM_PLACEHOLDER_PASSWORD) == 0;

  Wire.begin(PIN_SDA, PIN_SCL);
  lcd.init();
  lcd.backlight();
  // Custom char 1: solid filled arrowhead for the vehicle-select
  // cursor (Greg, Dec 22, 2026), replacing the '>'.
  static uint8_t arrowhead[8] = {0x08, 0x0C, 0x0E, 0x0F, 0x0E, 0x0C, 0x08, 0x00};
  lcd.createChar(1, arrowhead);

  ESP32Encoder::useInternalWeakPullResistors = puType::none;   // external 5.1k + 0.1 uF
  encProf.attachFullQuad(PIN_PROF_A, PIN_PROF_B);
  encEct.attachFullQuad(PIN_ECT_A, PIN_ECT_B);
  encApp.attachFullQuad(PIN_APP_A, PIN_APP_B);
  encVss.attachFullQuad(PIN_VSS_A, PIN_VSS_B);
  for (ESP32Encoder* e : {&encProf, &encEct, &encApp, &encVss}) { e->setFilter(1023); e->clearCount(); }

  g_cmdQ = xQueueCreate(32, sizeof(Cmd));
  g_simMux = xSemaphoreCreateMutex();
  g_sim.setTx(canTx, nullptr);
  g_sim.setAllocator(psAlloc);
  g_sim.loadProfile(0, millis());
  // Boot to key off, not KOEO: loadProfile leaves the key on, so turn
  // it off here, before the first status publish. The tool powers up
  // on pin 16, the network stays quiet, and the student has to connect
  // the tool, then press the run button to KOEO, then again to start.
  // That is the habit this box is teaching: do not try to handshake
  // with a car that is off.
  g_sim.setKey(false, millis());
  publishStatus();

  webBegin();   // web page live before the first vehicle answers (startup step 1)

  digitalWrite(PIN_DLC16, HIGH);
  twaiStart();
  xTaskCreatePinnedToCore(canTask, "can", 8192, nullptr, 20, nullptr, 1);
  xTaskCreatePinnedToCore(uiTask, "ui", 6144, nullptr, 5, nullptr, 0);
}

void loop() { webLoop(); }
