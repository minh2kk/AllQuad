/*
  AllQuad hand-held transmitter (ESP32 + SX1278 LoRa 433 MHz or nRF24L01+, SH1106 OLED, encoder).
  Adapted from the TXESP32 sketch (same board, same wiring) for the AllQuad flight controller:
  the FC has the same radio chip on its own SPI bus (parameter rx_radio 1 = LoRa, 2 = nRF24) and
  speaks the protocol in aqradio_proto.h (keep that file identical to src/rx/aqradio_proto.h).

  - 12 channels (AETR + switches + the two pots) at ~21 Hz (LoRa) / 100 Hz (nRF24)
  - telemetry on the OLED: mode, battery, height, GPS, link quality, arming blockers, FC messages
  - AllQuad parameters by name from the encoder menu (read / change / save to the FC flash), only
    with the ARM switch off and only while the FC is disarmed (the FC refuses otherwise)
  - stick calibration kept in the ESP32 EEPROM, as before

  Libraries (Arduino library manager): LoRa (Sandeep Mistry), RF24 (TMRh20), Adafruit SH110X,
  Adafruit GFX (the encoder is read here, no library). Board: ESP32 Dev Module. See README.md for the wiring and the FC side.
*/
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <EEPROM.h>
#include <LoRa.h>
#include <SPI.h>
#include <Wire.h>

#include "RF24.h"
#include "aqradio_proto.h"

// ======================= SETTINGS =======================
#ifndef RF
#define RF 0                 // 0: SX1278 LoRa 433 MHz (FC rx_radio 1), 1: nRF24L01+ 2.4 GHz (FC rx_radio 2)
#endif
#ifndef LINK_ID
#define LINK_ID 0            // must match the FC parameter radio_id (0-255)
#endif
#define LORA_POWER_DBM 10    // 2-17. 10 dBm = 10 mW: the usual legal limit at 433 MHz (check your country)
#define STICK_DEADBAND 20    // us around the centre of roll / pitch / yaw
#define ARM_ON_LEVEL HIGH    // bt1 level that means ARM (the old sketch: HIGH with the pull-up)
#define RTH_ON_LEVEL HIGH    // bp1
#define POSHOLD_ON_LEVEL HIGH  // bp2
#define ALTHOLD_ON_LEVEL HIGH  // bt2: ALTHOLD (else ANGLE)
#define ENC_COUNTS_PER_STEP 4  // quadrature edges per menu step (KY-040: 4 per click; 2 if one click skips)

// ======================= PINS (unchanged) =======================
#define LORA_SCK 18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_SS 5
#define LORA_RST 4
#define LORA_DIO0 17
#define NRF_CE 4             // the nRF24 module sits on the same header: CE 4, CSN 5
#define NRF_CSN 5
#define PIN_THROTTLE 35
#define PIN_YAW 33
#define PIN_ROLL 32
#define PIN_PITCH 34
#define PIN_VRT 25
#define PIN_VRP 26
#define PIN_BT1 14           // ARM
#define PIN_BT2 27           // ANGLE / ALTHOLD
#define PIN_BP1 12           // RTH
#define PIN_BP2 13           // POSHOLD
#define ENC_CLK 39
#define ENC_DT 36
#define ENC_SW 15
#define OLED_ADDR 0x3C

Adafruit_SH1106G display(128, 64, &Wire, -1);
// rotary encoder: both pins on interrupts, Gray-code table (bounces cancel out). GPIO 36 / 39 have no
// internal pull-ups: the encoder board's resistors (or external 10k to 3.3 V) are needed, as before.
static volatile int32_t encCount = 0;
static volatile uint8_t encState = 0;
static void IRAM_ATTR encIsr() {
  static const int8_t step[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
  uint8_t s = (uint8_t)((digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT));
  encCount += step[(encState << 2) | s];
  encState = s;
}
RF24 nrf(NRF_CE, NRF_CSN);

// ======================= stick calibration (EEPROM, same layout as before) =======================
#define ADDR_MAXMIN_BASE 24
static const uint8_t calPin[6] = {PIN_THROTTLE, PIN_YAW, PIN_ROLL, PIN_PITCH, PIN_VRT, PIN_VRP};
static const char* const calName[6] = {"Throttle", "Yaw", "Roll", "Pitch", "Pot VRT", "Pot VRP"};
static uint16_t cal[12] = {475, 2530, 650, 3130, 1080, 3480, 999, 3245, 1000, 4095, 1000, 4095};
static uint16_t calTmp[12];

static bool calOk(const uint16_t* c) {
  for (int i = 0; i < 12; i += 2)
    if (c[i + 1] > 4095 || c[i + 1] <= c[i] + 100) return false;
  return true;
}
static void loadCal() {
  uint16_t c[12];
  for (int i = 0; i < 12; i++) EEPROM.get(ADDR_MAXMIN_BASE + i * 2, c[i]);
  if (calOk(c)) memcpy(cal, c, sizeof(cal));
}
static void saveCal() {
  if (!calOk(calTmp)) return;
  memcpy(cal, calTmp, sizeof(cal));
  for (int i = 0; i < 12; i++) EEPROM.put(ADDR_MAXMIN_BASE + i * 2, cal[i]);
  EEPROM.commit();
}

// ======================= controls =======================
static uint16_t ch[AQR_CHANNELS];
static bool armSw = false, rthSw = false, holdSw = false, altSw = false;

static uint16_t mapCal(int raw, int k, bool centred) {
  long v = map(raw, cal[k * 2], cal[k * 2 + 1], 1000, 2000);
  if (v < 1000) v = 1000;
  if (v > 2000) v = 2000;
  if (centred && labs(v - 1500) <= STICK_DEADBAND) v = 1500;
  return (uint16_t)v;
}
static bool debounced(uint8_t pin, uint8_t& raw, uint8_t& stable, uint32_t& changed, uint32_t now) {
  uint8_t v = digitalRead(pin);
  if (v != raw) { raw = v; changed = now; }
  if (now - changed >= 30) stable = raw;
  return stable;
}
static void readControls() {
  uint32_t now = millis();
  static bool init = false;
  static uint8_t r[4], s[4];
  static uint32_t c[4];
  static const uint8_t pins[4] = {PIN_BT1, PIN_BP1, PIN_BP2, PIN_BT2};
  if (!init) {
    for (int i = 0; i < 4; i++) { r[i] = s[i] = digitalRead(pins[i]); c[i] = now; }
    init = true;
  }
  armSw = debounced(PIN_BT1, r[0], s[0], c[0], now) == ARM_ON_LEVEL;
  rthSw = debounced(PIN_BP1, r[1], s[1], c[1], now) == RTH_ON_LEVEL;
  holdSw = debounced(PIN_BP2, r[2], s[2], c[2], now) == POSHOLD_ON_LEVEL;
  altSw = debounced(PIN_BT2, r[3], s[3], c[3], now) == ALTHOLD_ON_LEVEL;
  // AllQuad default channel order AETR (rc_map) and mode ranges (AUX1 = ch 5 ...)
  ch[0] = mapCal(analogRead(PIN_ROLL), 2, true);
  ch[1] = mapCal(analogRead(PIN_PITCH), 3, true);
  ch[2] = mapCal(analogRead(PIN_THROTTLE), 0, false);
  ch[3] = mapCal(analogRead(PIN_YAW), 1, true);
  ch[4] = armSw ? 2000 : 1000;                          // AUX1: ARM
  ch[5] = altSw ? 2000 : 1500;                          // AUX2: mid ANGLE, high ALTHOLD
  ch[6] = rthSw ? 2000 : holdSw ? 1500 : 1000;          // AUX3: mid POSHOLD, high RTH (RTH wins)
  ch[7] = 1000;                                         // AUX4: MISSION / LAND off
  ch[8] = 1000;                                         // AUX5: BEEPER off
  ch[9] = 1000;                                         // AUX6: TURTLE off
  ch[10] = mapCal(analogRead(PIN_VRT), 4, false);       // AUX7: pot VRT (assign it in the configurator)
  ch[11] = mapCal(analogRead(PIN_VRP), 5, false);       // AUX8: pot VRP
}

// ======================= telemetry from the FC =======================
struct Telem {
  uint32_t statusMs = 0, posMs = 0, msgMs = 0, packets = 0;
  uint8_t mode = 0, bat = 0, flags = 0, sats = 0, fcRssi = 0, lq = 0, warn = 0, fix = 0, msgNo = 0;
  float volts = 0, amps = 0, alt = 0, vz = 0, roll = 0, pitch = 0, gs = 0, hacc = 0, altMsl = 0, gpsHz = 0;
  uint16_t mah = 0, heading = 0, homeDist = 0, homeBrg = 0, blockers = 0;
  int32_t lat = 0, lon = 0;
  char msg[27] = {};
} tl;
static int lastRssi = 0;  // what the TX hears from the FC (LoRa)

// parameter being read / written
struct ParamJob {
  bool busy = false;
  uint8_t op = 0, tries = 0;
  char name[17] = {};
  int32_t value = 0;
  uint32_t sentMs = 0;
  // the answer
  bool answered = false;
  uint8_t status = 0;
  int32_t got = 0;
} job;

static void decodeTelem(const uint8_t* t) {
  uint32_t now = millis();
  tl.packets++;
  switch (t[1]) {
    case AQR_T_STATUS:
      tl.mode = t[3]; tl.bat = t[4]; tl.flags = t[5];
      tl.volts = aqrU16(t + 6) * 0.01f; tl.amps = aqrI16(t + 8) * 0.1f; tl.mah = aqrU16(t + 10);
      tl.sats = t[12]; tl.fcRssi = t[13]; tl.lq = t[14]; tl.warn = t[15];
      tl.alt = aqrI16(t + 16) * 0.1f; tl.vz = aqrI16(t + 18) * 0.01f;
      tl.roll = aqrI16(t + 20) * 0.1f; tl.pitch = aqrI16(t + 22) * 0.1f;
      tl.heading = aqrU16(t + 24); tl.homeDist = aqrU16(t + 26); tl.blockers = aqrU16(t + 28);
      tl.statusMs = now;
      break;
    case AQR_T_POSITION:
      tl.sats = t[3]; tl.fix = t[4]; tl.flags = t[5];
      tl.lat = aqrI32(t + 6); tl.lon = aqrI32(t + 10);
      tl.gs = aqrU16(t + 14) * 0.01f; tl.homeDist = aqrU16(t + 18); tl.homeBrg = aqrU16(t + 20);
      tl.hacc = aqrU16(t + 22) * 0.01f; tl.altMsl = aqrI16(t + 24) * 0.1f; tl.gpsHz = t[26] * 0.1f;
      tl.posMs = now;
      break;
    case AQR_T_PARAM:
      if (job.busy && (job.op == AQR_OP_SAVE || !strncmp((const char*)t + 8, job.name, 16))) {
        job.busy = false;
        job.answered = true;
        job.status = t[3];
        job.got = aqrI32(t + 4);
      }
      break;
    case AQR_T_MESSAGE:
      if (t[3] != tl.msgNo) {
        tl.msgNo = t[3];
        memcpy(tl.msg, t + 4, 26);
        tl.msg[26] = 0;
        tl.msgMs = now;
      }
      break;
  }
}

static void startJob(uint8_t op, const char* name, float value) {
  job = ParamJob();
  job.busy = true;
  job.op = op;
  strncpy(job.name, name ? name : "", 16);
  job.value = (int32_t)lroundf(value * 1000.0f);
}

// ======================= radio =======================
static uint8_t seq = 0, slotSeq = 0;
static uint32_t nextSendMs = 0, txStartMs = 0, sent = 0, replies = 0, missed = 0, txErrors = 0;
static bool txBusy = false, slotReply = false, slotGotReply = false;
static uint8_t counter = 0;
static float linkQ = 0;  // replies received / asked (%)

#if !RF
static uint8_t loraReg(uint8_t reg) {
  SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);
  SPI.transfer(reg & 0x7F);
  uint8_t v = SPI.transfer(0);
  digitalWrite(LORA_SS, HIGH);
  SPI.endTransaction();
  return v;
}
static void loraRegWrite(uint8_t reg, uint8_t v) {
  SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  digitalWrite(LORA_SS, LOW);
  SPI.transfer(reg | 0x80);
  SPI.transfer(v);
  digitalWrite(LORA_SS, HIGH);
  SPI.endTransaction();
}
#endif

static void radioBegin() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
#if RF
  if (!nrf.begin()) { Serial.println("nRF24 not found"); while (1) delay(100); }
  nrf.setChannel(aqrNrfChannel(LINK_ID));
  nrf.setDataRate(RF24_250KBPS);
  nrf.setPALevel(RF24_PA_MAX);   // 0 dBm
  nrf.setCRCLength(RF24_CRC_16);
  nrf.setAutoAck(true);
  nrf.enableDynamicPayloads();
  nrf.enableAckPayload();        // the FC answers in the acknowledgement
  nrf.setRetries(5, 2);          // 1.5 ms between tries: needed for a 32-byte ack payload at 250 kbit/s
  nrf.openWritingPipe(0xF0F0F0F0F0LL);  // AQR_NRF_ADDR
  nrf.stopListening();
#else
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(AQR_LORA_FREQ_HZ)) { Serial.println("LoRa not found"); while (1) delay(100); }
  LoRa.setSpreadingFactor(AQR_LORA_SF);
  LoRa.setSignalBandwidth(AQR_LORA_BW_HZ);
  LoRa.setCodingRate4(AQR_LORA_CR_DENOM);
  LoRa.setPreambleLength(AQR_LORA_PREAMBLE);
  LoRa.setSyncWord(AQR_LORA_SYNC);
  LoRa.enableCrc();
  LoRa.setTxPower(LORA_POWER_DBM);
  loraRegWrite(0x36, 0x02);  // SX127x errata 2.1 (BW 500 kHz, 433 MHz band)
  loraRegWrite(0x3A, 0x7F);
  LoRa.idle();
#endif
  nextSendMs = millis();
}

static void radioService() {
  uint32_t now = millis();
#if !RF
  if (txBusy) {  // our packet on the air (~20 ms)
    if ((loraReg(0x01) & 0x07) == 0x03) {
      if (now - txStartMs > 60) { txErrors++; LoRa.idle(); txBusy = false; }
      return;
    }
    txBusy = false;
    if (slotReply) LoRa.receive();
    else LoRa.idle();
  }
  if (slotReply && !slotGotReply) {
    int n = LoRa.parsePacket();
    if (n) {
      uint8_t t[32];
      int k = 0;
      while (LoRa.available()) { int b = LoRa.read(); if (k < 32) t[k] = (uint8_t)b; k++; }
      if (k == AQR_TELEM_SIZE && aqrTelemValid(t, k) && t[2] == slotSeq) {
        slotGotReply = true;
        lastRssi = LoRa.packetRssi();
        decodeTelem(t);
      }
      LoRa.idle();
    }
  }
#endif
  if ((int32_t)(now - nextSendMs) < 0) return;
  if (slotReply) {
    linkQ = linkQ * 0.9f + (slotGotReply ? 10.0f : 0.0f);
    if (slotGotReply) replies++; else missed++;
  }
  readControls();
  slotSeq = seq++;
  // parameter work only with the ARM switch off (the FC also refuses it while armed)
  if (job.busy && armSw) job.busy = false;
  bool param = false;
#if RF
  param = job.busy && (counter % 10 == 0);
  slotReply = false;
#else
  slotReply = (counter % AQR_REPLY_EVERY) == 0;
  param = job.busy && slotReply;
#endif
  counter++;
  if (param && now - job.sentMs < 250) param = false;  // wait for the answer before asking again
  uint8_t p[AQR_PARAM_SIZE];
  int len;
  if (param) {
    aqrBuildParam(p, slotSeq, slotReply ? AQR_FLAG_REPLY : 0, LINK_ID, job.op, job.value, job.name);
    len = AQR_PARAM_SIZE;
    job.sentMs = now;
    if (++job.tries > 8) job.busy = false;  // no answer: give up (shown as "no answer")
  } else {
    aqrBuildControl(p, slotSeq, slotReply ? AQR_FLAG_REPLY : 0, LINK_ID, ch);
    len = AQR_CONTROL_SIZE;
  }
  slotGotReply = false;
#if RF
  nextSendMs += AQR_NRF_PERIOD_MS;
  if ((int32_t)(now - nextSendMs) >= 0) nextSendMs = now + AQR_NRF_PERIOD_MS;
  bool ok = nrf.write(p, len);
  sent++;
  if (!ok) txErrors++;
  linkQ = linkQ * 0.97f + (ok ? 3.0f : 0.0f);
  while (ok && nrf.available()) {
    uint8_t t[32];
    uint8_t n = nrf.getDynamicPayloadSize();
    if (n > 32) { nrf.flush_rx(); break; }
    nrf.read(t, n);
    if (n == AQR_TELEM_SIZE && aqrTelemValid(t, n)) { replies++; decodeTelem(t); }
  }
#else
  uint32_t period = slotReply ? AQR_REPLY_PERIOD_MS : AQR_PERIOD_MS;
  nextSendMs += period;
  if ((int32_t)(now - nextSendMs) >= 0) nextSendMs = now + period;
  if (!LoRa.beginPacket()) { txErrors++; return; }
  LoRa.write(p, len);
  if (!LoRa.endPacket(true)) { txErrors++; LoRa.idle(); return; }
  txBusy = true;
  txStartMs = millis();
  sent++;
#endif
}

// ======================= AllQuad parameters on the menu =======================
struct PItem { const char* name; const char* label; float step; uint8_t dec; };
static const PItem grpPid[] = {
    {"roll_p", "Roll P", 1, 0},   {"roll_i", "Roll I", 1, 0},   {"roll_d", "Roll D", 1, 0},
    {"pitch_p", "Pitch P", 1, 0}, {"pitch_i", "Pitch I", 1, 0}, {"pitch_d", "Pitch D", 1, 0},
    {"yaw_p", "Yaw P", 1, 0},     {"yaw_i", "Yaw I", 1, 0},
};
static const PItem grpLevel[] = {
    {"angle_p", "Angle P", 0.1f, 1},        {"angle_limit", "Angle lim", 1, 0},
    {"roll_max_rate", "Roll rate", 10, 0},  {"yaw_max_rate", "Yaw rate", 10, 0},
    {"hover_throttle", "Hover thr", 0.01f, 2}, {"alt_pos_p", "Alt P", 0.05f, 2},
    {"alt_vel_p", "Vz P", 0.01f, 2},        {"alt_vel_i", "Vz I", 0.01f, 2},
};
static const PItem grpNav[] = {
    {"rth_alt", "RTH alt m", 1, 0},       {"rth_speed", "RTH m/s", 0.5f, 1},
    {"rth_land", "RTH land", 1, 0},       {"land_speed", "Land m/s", 0.1f, 1},
    {"pos_p", "Pos P", 0.05f, 2},         {"pos_vel_p", "Vel P", 0.1f, 1},
    {"pos_max_speed", "Max m/s", 0.5f, 1}, {"pos_max_angle", "Max tilt", 1, 0},
};
static const PItem grpSafety[] = {
    {"fs_action", "FS action", 1, 0},       {"fs_delay_ms", "FS delay", 50, 0},
    {"bat_capacity", "Bat mAh", 50, 0},     {"bat_reserve_pct", "Reserve %", 1, 0},
    {"bat_smart_rth", "Smart RTH", 1, 0},   {"thr_limit_pct", "Thr limit", 1, 0},
};
struct Group { const char* title; const PItem* items; int n; };
static const Group groups[] = {
    {"PID", grpPid, sizeof(grpPid) / sizeof(PItem)},
    {"Level & alt", grpLevel, sizeof(grpLevel) / sizeof(PItem)},
    {"GPS & RTH", grpNav, sizeof(grpNav) / sizeof(PItem)},
    {"Failsafe/bat", grpSafety, sizeof(grpSafety) / sizeof(PItem)},
};
static const int GROUPS = sizeof(groups) / sizeof(Group);
static float pval[8];
static uint8_t pstate[8];  // 0 unknown, 1 known, 2 refused / unknown name
static int fetchIdx = -1;  // reading the group's values one by one

// ======================= menu =======================
enum Screen { MAIN, MENU, GROUP, EDIT, CAL_LIST, CAL_RUN, INFO };
static Screen screen = MAIN;
static int sel = 0, grp = 0, calSel = 0, mainPage = 0;
static float editVal = 0;
static bool needDraw = true;
static const char* const menuItems[] = {"PID", "Level & alt", "GPS & RTH", "Failsafe/bat", "Save to FC flash",
                                        "Stick calibration", "Link info", "Exit"};
static const int MENU_N = sizeof(menuItems) / sizeof(menuItems[0]);
static char note[22] = "";
static uint32_t noteMs = 0;

static void setNote(const char* s) { strncpy(note, s, sizeof(note) - 1); noteMs = millis(); needDraw = true; }

static void serviceParams() {
  if (job.answered) {
    job.answered = false;
    if (job.op == AQR_OP_SAVE) setNote(job.status == AQR_ST_SAVED ? "Saved on the FC" : "FC armed: not saved");
    else if (screen == GROUP || screen == EDIT) {
      for (int i = 0; i < groups[grp].n; i++)
        if (!strcmp(groups[grp].items[i].name, job.name)) {
          pstate[i] = job.status == AQR_ST_OK ? 1 : 2;
          if (job.status == AQR_ST_OK) pval[i] = job.got / 1000.0f;
        }
      if (job.op == AQR_OP_SET)
        setNote(job.status == AQR_ST_OK ? "Set (not saved yet)" : job.status == AQR_ST_ARMED ? "FC armed: refused" : "Unknown param");
    }
    needDraw = true;
  } else if (!job.busy && job.tries > 8) {
    job.tries = 0;
    setNote("FC: no answer");
  }
  // reading the open group's values
  if (screen == GROUP && fetchIdx >= 0 && !job.busy) {
    if (fetchIdx < groups[grp].n) { startJob(AQR_OP_GET, groups[grp].items[fetchIdx].name, 0); fetchIdx++; }
    else fetchIdx = -1;
  }
}

static void press() {
  if (armSw && screen != MAIN) { screen = MAIN; needDraw = true; return; }
  switch (screen) {
    case MAIN:
      if (armSw) { mainPage = (mainPage + 1) % 3; break; }  // armed: the button only turns the pages
      screen = MENU; sel = 0; break;
    case MENU:
      if (sel < GROUPS) {
        grp = sel; screen = GROUP; sel = 0;
        memset(pstate, 0, sizeof(pstate));
        fetchIdx = 0;
      } else if (sel == GROUPS) { startJob(AQR_OP_SAVE, "", 0); setNote("Saving..."); }
      else if (sel == GROUPS + 1) { screen = CAL_LIST; calSel = 0; memcpy(calTmp, cal, sizeof(cal)); }
      else if (sel == GROUPS + 2) screen = INFO;
      else screen = MAIN;
      break;
    case GROUP:
      if (sel >= groups[grp].n) { screen = MENU; sel = grp; fetchIdx = -1; }
      else if (pstate[sel] == 1) { editVal = pval[sel]; screen = EDIT; }
      else setNote("Value not read yet");
      break;
    case EDIT:  // press: send the new value, back to the list
      startJob(AQR_OP_SET, groups[grp].items[sel].name, editVal);
      pstate[sel] = 0;
      screen = GROUP;
      break;
    case CAL_LIST:
      if (calSel < 6) {  // this axis starts again from nothing; the others keep what was done
        calTmp[calSel * 2] = 4095;
        calTmp[calSel * 2 + 1] = 0;
        screen = CAL_RUN;
      } else if (calSel == 6) {
        if (calOk(calTmp)) { saveCal(); setNote("Calibration saved"); } else setNote("Move every stick fully");
        screen = MENU; sel = GROUPS + 1;
      } else { screen = MENU; sel = GROUPS + 1; }
      break;
    case CAL_RUN:  // the new range stays in calTmp until "Save" on the list
      screen = CAL_LIST; break;
    case INFO: screen = MENU; sel = GROUPS + 2; break;
  }
  needDraw = true;
}

static void turn(int d) {
  if (armSw && screen == MAIN) return;
  switch (screen) {
    case MAIN: mainPage = (mainPage + 3 + d) % 3; break;
    case MENU: sel = (sel + MENU_N + d) % MENU_N; break;
    case GROUP: sel = (sel + groups[grp].n + 1 + d) % (groups[grp].n + 1); break;
    case EDIT: {
      const PItem& it = groups[grp].items[sel];
      editVal += d * it.step;
      if (editVal < 0) editVal = 0;
      editVal = roundf(editVal / it.step) * it.step;
      break;
    }
    case CAL_LIST: calSel = (calSel + 8 + d) % 8; break;
    default: break;
  }
  needDraw = true;
}

static void serviceInput() {
  if (armSw && screen != MAIN) { screen = MAIN; needDraw = true; }  // ARM switch on: menus closed
  static uint8_t raw = 1, stable = 1;
  static uint32_t changed = 0;
  uint8_t v = digitalRead(ENC_SW);
  uint32_t now = millis();
  if (v != raw) { raw = v; changed = now; }
  if (v != stable && now - changed >= 30) {
    stable = v;
    if (!stable) press();
  }
  static int32_t prev = 0;
  int32_t cur = encCount;
  while (cur - prev >= ENC_COUNTS_PER_STEP) { prev += ENC_COUNTS_PER_STEP; turn(1); }
  while (prev - cur >= ENC_COUNTS_PER_STEP) { prev -= ENC_COUNTS_PER_STEP; turn(-1); }
  if (screen == CAL_RUN) {  // record the range while the stick moves
    int raw2 = analogRead(calPin[calSel]);
    uint16_t& lo = calTmp[calSel * 2];
    uint16_t& hi = calTmp[calSel * 2 + 1];
    if (raw2 < lo) lo = raw2;
    if (raw2 > hi) hi = raw2;
    needDraw = true;
  }
}

// ======================= display =======================
#define OLED_MARGIN_MS (RF ? 2 : 4)  // nRF24: the packet write itself takes ~3 ms of the 10 ms period
static bool oledReady = false, oledPending = false;
static uint8_t oledPage = 0, oledColumn = 0;
#include "oled_service.h"

static const char* const modeNames[AQR_MODE_COUNT] = AQR_MODE_NAMES;
static const char* const blockerNames[16] = {"NO RX", "THROTTLE", "ANGLE", "SW AT BOOT", "CALIBRATING", "BATTERY",
                                             "NO IMU", "CLI", "FAILSAFE", "ACC CAL", "BARO", "COMPASS",
                                             "GPS", "FENCE", "CPU LOAD", "NAV MODE"};

static void drawMain() {
  uint32_t now = millis();
  bool fresh = tl.statusMs && now - tl.statusMs < 1500;
  display.setCursor(0, 0);
  if (!fresh) {
    display.print("NO TELEMETRY");
    display.setCursor(0, 12);
    display.print(armSw ? "ARM switch ON" : "ARM switch off");
    display.setCursor(0, 24);
    display.print("THR "); display.print(ch[2]);
    display.setCursor(0, 36);
    display.print("Sent "); display.print(sent); display.print(" Err "); display.print(txErrors);
    display.setCursor(0, 48);
    display.print(RF ? "nRF24 ch " : "LoRa 433.5 id "); display.print(RF ? aqrNrfChannel(LINK_ID) : LINK_ID);
    return;
  }
  // line 1: mode + armed, link quality
  display.print(tl.mode < AQR_MODE_COUNT ? modeNames[tl.mode] : "?");
  display.print((tl.flags & AQR_S_ARMED) ? " ARMED" : " disarm");
  display.setCursor(98, 0);
  display.print((int)linkQ); display.print("%");
  display.setCursor(0, 10);
  if (mainPage == 0) {
    display.print(tl.volts, 2); display.print("V "); display.print(tl.bat); display.print("% ");
    display.print(tl.amps, 1); display.print("A");
    display.setCursor(0, 20);
    display.print("ALT "); display.print(tl.alt, 1); display.print(" VZ "); display.print(tl.vz, 1);
    display.setCursor(0, 30);
    display.print("GPS "); display.print(tl.sats); display.print((tl.flags & AQR_S_GPS_FIX) ? " FIX" : " nofix");
    display.print((tl.flags & AQR_S_HOME) ? " H " : " - "); display.print(tl.homeDist); display.print("m");
    display.setCursor(0, 40);
    if (tl.warn & AQR_W_BAT_CRIT) display.print("BATTERY CRITICAL");
    else if (tl.warn & AQR_W_BAT_LOW) display.print("BATTERY LOW");
    else if (tl.warn & AQR_W_RX_LOST) display.print("FC: RC LOST");
    else if (tl.blockers && !(tl.flags & AQR_S_ARMED)) {
      int b = 0;
      while (b < 16 && !(tl.blockers & (1u << b))) b++;
      display.print("NO ARM: "); display.print(b < 16 ? blockerNames[b] : "?");
    } else if (tl.warn & AQR_W_GPS_GLITCH) display.print("GPS GLITCH");
    else if (tl.warn & AQR_W_OTHER) display.print("warning: see OSD");
    else display.print("OK");
  } else if (mainPage == 1) {
    display.print("Lat "); display.print(tl.lat * 1e-7, 6);
    display.setCursor(0, 20);
    display.print("Lon "); display.print(tl.lon * 1e-7, 6);
    display.setCursor(0, 30);
    display.print(tl.gs, 1); display.print("m/s acc "); display.print(tl.hacc, 1); display.print("m");
    display.setCursor(0, 40);
    display.print("Home "); display.print(tl.homeDist); display.print("m "); display.print(tl.homeBrg); display.print("deg");
  } else {
    display.print("R "); display.print(tl.roll, 0); display.print(" P "); display.print(tl.pitch, 0);
    display.print(" H "); display.print(tl.heading);
    display.setCursor(0, 20);
    display.print("FC hears "); display.print(tl.fcRssi ? -(int)tl.fcRssi : 0); display.print("dBm "); display.print(tl.lq); display.print("%");
    display.setCursor(0, 30);
    display.print("TX hears "); display.print(lastRssi); display.print("dBm");
    display.setCursor(0, 40);
    display.print(tl.mah); display.print("mAh  GPS "); display.print(tl.gpsHz, 0); display.print("Hz");
  }
  // last line: the newest FC message for 10 s
  display.setCursor(0, 54);
  if (tl.msgMs && now - tl.msgMs < 10000) display.print(tl.msg);
  else { display.print("REQ "); display.print(rthSw ? "RTH" : holdSw ? "POSHOLD" : altSw ? "ALTHOLD" : "ANGLE"); }
}

static void drawList(const char* const* items, int n, int cur) {
  int first = cur - 3;
  if (first < 0) first = 0;
  if (first > n - 7) first = n - 7 < 0 ? 0 : n - 7;
  for (int r = 0; r < 7 && first + r < n; r++) {
    display.setCursor(0, r * 9);
    display.print(first + r == cur ? ">" : " ");
    display.print(items[first + r]);
  }
}

static void draw() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  switch (screen) {
    case MAIN: drawMain(); break;
    case MENU: drawList(menuItems, MENU_N, sel); break;
    case GROUP: {
      const Group& g = groups[grp];
      int n = g.n + 1, first = sel - 3;
      if (first < 0) first = 0;
      if (first > n - 6) first = n - 6 < 0 ? 0 : n - 6;
      for (int r = 0; r < 6 && first + r < n; r++) {
        int i = first + r;
        display.setCursor(0, r * 9);
        display.print(i == sel ? ">" : " ");
        if (i == g.n) { display.print("Back"); continue; }
        display.print(g.items[i].label);
        display.setCursor(80, r * 9);
        if (pstate[i] == 1) display.print(pval[i], g.items[i].dec);
        else display.print(pstate[i] == 2 ? "n/a" : "...");
      }
      break;
    }
    case EDIT: {
      const PItem& it = groups[grp].items[sel];
      display.setCursor(0, 0); display.print(it.label);
      display.setCursor(0, 12); display.print("("); display.print(it.name); display.print(")");
      display.setTextSize(2);
      display.setCursor(0, 26); display.print(editVal, it.dec);
      display.setTextSize(1);
      display.setCursor(0, 46); display.print("step "); display.print(it.step, it.dec);
      display.setCursor(0, 55); display.print("press: send to FC");
      break;
    }
    case CAL_LIST: {
      static const char* const items[8] = {"Throttle", "Yaw", "Roll", "Pitch", "Pot VRT", "Pot VRP", "Save", "Back"};
      drawList(items, 8, calSel);
      break;
    }
    case CAL_RUN:
      display.setCursor(0, 0); display.print(calName[calSel]); display.print(": move fully");
      display.setCursor(0, 16); display.print("Min "); display.print(calTmp[calSel * 2]);
      display.setCursor(0, 28); display.print("Max "); display.print(calTmp[calSel * 2 + 1]);
      display.setCursor(0, 40); display.print("Now "); display.print(analogRead(calPin[calSel]));
      display.setCursor(0, 55); display.print("press: done");
      break;
    case INFO:
      display.setCursor(0, 0); display.print(RF ? "nRF24 250k ch " : "LoRa 433.5 SF7 BW500");
      if (RF) display.print(aqrNrfChannel(LINK_ID));
      display.setCursor(0, 10); display.print("link id "); display.print(LINK_ID);
      display.setCursor(0, 20); display.print("sent "); display.print(sent);
      display.setCursor(0, 30); display.print("replies "); display.print(replies); display.print(" miss "); display.print(missed);
      display.setCursor(0, 40); display.print("tx err "); display.print(txErrors);
      display.setCursor(0, 50); display.print("telem "); display.print(tl.packets);
      break;
  }
  if (screen != MAIN && noteMs && millis() - noteMs < 2500) {  // short notice at the bottom
    display.fillRect(0, 54, 128, 10, SH110X_BLACK);
    display.setCursor(0, 55);
    display.print(note);
  }
}

// ======================= setup / loop =======================
void setup() {
  Serial.begin(115200);
  EEPROM.begin(128);
  loadCal();
  memcpy(calTmp, cal, sizeof(cal));
  pinMode(PIN_BT1, INPUT_PULLUP);
  pinMode(PIN_BT2, INPUT);
  pinMode(PIN_BP1, INPUT_PULLUP);
  pinMode(PIN_BP2, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  pinMode(ENC_CLK, INPUT);
  pinMode(ENC_DT, INPUT);
  encState = (uint8_t)((digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT));
  attachInterrupt(digitalPinToInterrupt(ENC_CLK), encIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT), encIsr, CHANGE);
  delay(250);
  Wire.begin();
  Wire.setClock(400000);
  oledReady = display.begin(OLED_ADDR, true);
  Wire.setTimeOut(2);
  display.clearDisplay();
  readControls();
  radioBegin();
}

void loop() {
  radioService();
  serviceInput();
  serviceParams();
  serviceDisplay();  // the OLED goes out 32 bytes at a time between radio packets
  static uint32_t lastDrawMs = 0;
  uint32_t now = millis();
  if (now - noteMs > 2500 && noteMs) { noteMs = 0; needDraw = true; }
  // drawing into the buffer takes 1-2 ms: only with 5 ms to spare before the next packet
  bool drawDue = oledReady && !oledPending && (int32_t)(nextSendMs - now) >= 5 && now - lastDrawMs >= 100 &&
                 (needDraw || screen == MAIN || now - lastDrawMs >= 500);
  if (drawDue) {
    lastDrawMs = now;
    needDraw = false;
    draw();
    queueDisplay();
  }
  // nothing due for a while: give the CPU back instead of spinning (packets keep their timing: the
  // slots are 10 / 30 / 100 ms, a 1 ms sleep only shifts the next check)
  now = millis();
  if ((int32_t)(nextSendMs - now) > 3 && !oledPending && screen != CAL_RUN && !(slotReply && !slotGotReply)) delay(1);
}
