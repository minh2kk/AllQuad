// AllQuad - link layer of the TX/ hand-held transmitter (see aqradio_link.h, aqradio_proto.h)
#include "aqradio_link.h"

#include <math.h>
#include <string.h>

#include "../bus/bus.h"
#include "../config/config.h"
#include "aqradio_proto.h"

namespace drv {

using namespace fc;

static int16_t clamp16(float v) {
  if (!(v == v)) return 0;
  if (v > 32767.0f) return 32767;
  if (v < -32768.0f) return -32768;
  return (int16_t)lrintf(v);
}
static uint16_t clampU16(float v) {
  if (!(v > 0)) return 0;
  if (v > 65535.0f) return 65535;
  return (uint16_t)lrintf(v);
}

AqrLink::Result AqrLink::handle(const uint8_t* p, int n, int rssi, uint32_t nowMs, bool armed, RcInput& rc) {
  bool control = n == AQR_CONTROL_SIZE && p[0] == AQR_CONTROL;
  bool param = n == AQR_PARAM_SIZE && p[0] == AQR_PARAM;
  if ((!control && !param) || p[1] != AQR_VERSION || p[4] != id_) {
    rejected_++;
    return IGNORED;
  }
  // link quality from the packet numbers: every packet the transmitter sent and we missed counts
  uint8_t seq = p[2];
  int missed = seqKnown_ ? (uint8_t)(seq - seq_ - 1) : 0;
  if (missed > 50) missed = 0;  // transmitter restarted / long gap: the failsafe timeout covers that
  for (int i = 0; i < missed; i++) lq_ *= 0.95f;
  lq_ = lq_ * 0.95f + 100.0f * 0.05f;
  if (!seqKnown_) lq_ = 100.0f;
  seqKnown_ = true;
  seq_ = seq;
  reply_ = (p[3] & AQR_FLAG_REPLY) != 0;
  if (rssi) rssi_ = rssi;
  packets_++;
  if (param) {
    paramOp(p, armed);
    return PARAM;
  }
  uint16_t us[AQR_CHANNELS];
  aqrUnpackChannels(p + 5, us);
  for (int i = 0; i < RC_MAX_CH; i++) rc.ch[i] = i < AQR_CHANNELS ? us[i] : 1500;
  rc.count = AQR_CHANNELS;
  rc.failsafeFlag = false;
  rc.lastFrameMs = nowMs;
  rc.linkQuality = linkQuality();
  rc.rssiDbm = (int8_t)(rssi_ < -127 ? -127 : rssi_ > 0 ? 0 : rssi_);
  rc.everReceived = true;
  return CONTROL;
}

void AqrLink::paramOp(const uint8_t* p, bool armed) {
  char name[17];
  memcpy(name, p + 10, 16);
  name[16] = 0;
  uint8_t op = p[5];
  memcpy(paramName_, name, sizeof(paramName_));
  paramPending_ = true;
  paramMin_ = paramMax_ = 0x7FFF;
  if (op == AQR_OP_SAVE) {
    if (armed) { paramStatus_ = AQR_ST_ARMED; return; }
    bus::saveRequest = true;  // the telemetry task writes the flash (as for the OSD menu)
    paramStatus_ = AQR_ST_SAVED;
    paramValue_ = 0;
    return;
  }
  int i = paramFind(name);
  if (i < 0) { paramStatus_ = AQR_ST_UNKNOWN; paramValue_ = 0; return; }
  const ParamInfo& pi = paramInfo(i);
  paramMin_ = clamp16(pi.min * 100.0f);
  paramMax_ = clamp16(pi.max * 100.0f);
  if (fabsf(pi.min) > 327.0f) paramMin_ = 0x7FFF;
  if (fabsf(pi.max) > 327.0f) paramMax_ = 0x7FFF;
  paramStatus_ = AQR_ST_OK;
  if (op == AQR_OP_SET) {
    if (armed) paramStatus_ = AQR_ST_ARMED;  // never retune a flying craft over a 433 MHz link
    else {
      float v = (float)aqrI32(p + 6) / 1000.0f;
      if (paramSet(bus::config, i, v)) bus::configChanged();
    }
  }
  float v = paramGet(bus::config, i);
  paramValue_ = (int32_t)lrintf(fmaxf(fminf(v * 1000.0f, 2.1e9f), -2.1e9f));
}

void AqrLink::buildTelemetry(uint8_t* t, uint32_t nowMs) {
  (void)nowMs;
  memset(t, 0, AQR_TELEM_SIZE);
  t[0] = AQR_TELEM;
  t[2] = seq_;
  if (!msgInit_) {  // only the messages from now on
    msgSeq_ = bus::messageSeq();
    msgInit_ = true;
  }
  char m[48];
  if (paramPending_) {
    paramPending_ = false;
    t[1] = AQR_T_PARAM;
    t[3] = paramStatus_;
    aqrPut32(t + 4, (uint32_t)paramValue_);
    memcpy(t + 8, paramName_, 16);
    aqrPut16(t + 24, (uint16_t)paramMin_);
    aqrPut16(t + 26, (uint16_t)paramMax_);
  } else if (bus::messageAfter(msgSeq_, m, sizeof(m))) {
    t[1] = AQR_T_MESSAGE;
    t[3] = ++msgNo_;
    size_t ml = strlen(m);
    memcpy(t + 4, m, ml < 26 ? ml : 26);
  } else if (++turn_ % 4 == 0) {
    GpsData g = bus::gps.get();
    VehicleStatus st = bus::status.get();
    NavEstimate e = bus::nav.get();
    bool have = bus::gps.seq() != 0;
    t[1] = AQR_T_POSITION;
    t[3] = have ? g.sats : 0;
    t[4] = have && g.fix3d ? 3 : 0;
    t[5] = (uint8_t)((st.armed ? AQR_S_ARMED : 0) | (st.failsafe ? AQR_S_FAILSAFE : 0) |
                     (have && g.fix3d ? AQR_S_GPS_FIX : 0) | (e.homeSet ? AQR_S_HOME : 0) |
                     (e.posValid ? AQR_S_POS_OK : 0) | (e.altValid ? AQR_S_ALT_OK : 0));
    aqrPut32(t + 6, (uint32_t)(int32_t)llround(have ? g.lat * 1e7 : 0));
    aqrPut32(t + 10, (uint32_t)(int32_t)llround(have ? g.lon * 1e7 : 0));
    aqrPut16(t + 14, clampU16(g.groundSpeed * 100.0f));
    aqrPut16(t + 16, clampU16(g.courseDeg * 10.0f));
    aqrPut16(t + 18, clampU16(st.homeDistance));
    aqrPut16(t + 20, clampU16(fmodf(st.homeBearingDeg + 360.0f, 360.0f)));
    aqrPut16(t + 22, clampU16(g.hAcc * 100.0f));
    aqrPut16(t + 24, (uint16_t)clamp16(g.altMsl * 10.0f));
    float hz = bus::gpsLink.rateHz * 10.0f;
    t[26] = (uint8_t)(hz > 255 ? 255 : hz < 0 ? 0 : hz);
  } else {
    VehicleStatus st = bus::status.get();
    BatteryState b = bus::battery.get();
    NavEstimate e = bus::nav.get();
    AttitudeState a = bus::attitude.get();
    GpsData g = bus::gps.get();
    RcInput rc = bus::rc.get();
    bool have = bus::gps.seq() != 0;
    t[1] = AQR_T_STATUS;
    t[3] = (uint8_t)st.mode;
    t[4] = b.percent;
    t[5] = (uint8_t)((st.armed ? AQR_S_ARMED : 0) | (st.failsafe ? AQR_S_FAILSAFE : 0) |
                     (have && g.fix3d ? AQR_S_GPS_FIX : 0) | (e.homeSet ? AQR_S_HOME : 0) |
                     (e.posValid ? AQR_S_POS_OK : 0) | (e.altValid ? AQR_S_ALT_OK : 0));
    aqrPut16(t + 6, clampU16(b.voltage * 100.0f));
    aqrPut16(t + 8, (uint16_t)clamp16(b.current * 10.0f));
    aqrPut16(t + 10, clampU16(b.mahDrawn));
    t[12] = have ? g.sats : 0;
    t[13] = (uint8_t)(rssi_ < 0 ? (rssi_ < -255 ? 255 : -rssi_) : 0);
    t[14] = linkQuality();
    uint32_t w = st.warnings;
    t[15] = (uint8_t)(((w & WARN_BAT_LOW) ? AQR_W_BAT_LOW : 0) | ((w & WARN_BAT_CRIT) ? AQR_W_BAT_CRIT : 0) |
                      (st.armBlockers ? AQR_W_ARM_BLOCKED : 0) | ((w & WARN_GPS_GLITCH) ? AQR_W_GPS_GLITCH : 0) |
                      ((w & ~(uint32_t)(WARN_BAT_LOW | WARN_BAT_CRIT | WARN_GPS_GLITCH | WARN_RX_LOST)) ? AQR_W_OTHER : 0) |
                      ((w & WARN_RX_LOST) || rc.failsafeFlag ? AQR_W_RX_LOST : 0));
    aqrPut16(t + 16, (uint16_t)clamp16(e.alt * 10.0f));
    aqrPut16(t + 18, (uint16_t)clamp16(e.vz * 100.0f));
    aqrPut16(t + 20, (uint16_t)clamp16(a.roll * 572.958f));
    aqrPut16(t + 22, (uint16_t)clamp16(a.pitch * 572.958f));
    float hd = e.yaw * 57.29578f;
    while (hd < 0) hd += 360.0f;
    aqrPut16(t + 24, clampU16(fmodf(hd, 360.0f)));
    aqrPut16(t + 26, clampU16(st.homeDistance));
    aqrPut16(t + 28, (uint16_t)(st.armBlockers & 0xFFFF));
  }
  aqrSealTelem(t);
}

}  // namespace drv
