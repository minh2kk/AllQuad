// AllQuad radio link v4: the ESP32 hand-held transmitter in TX/ (SX1278 LoRa 433 MHz or nRF24L01+)
// talking straight to a radio chip on the flight controller's SPI bus (rx_radio 1 / 2).
//
// THE SAME FILE is TX/aqradio_proto.h (the Arduino sketch cannot include files outside its folder); a
// host test checks that both copies are identical. Plain C / C++ (Arduino and the firmware).
//
//  TX -> FC  control  22 B: 'C', version, seq, flags, link id, 12 channels x 11 bit (value = us - 988)
//            param    28 B: 'S', version, seq, flags, link id, op, value (i32, x1000), name[16], 0, 0
//  FC -> TX  telemetry 32 B, CRC16 at 30: 'T', type, seq of the packet it answers, ...
//            type 1 status, 2 position, 3 parameter answer, 4 last FC message (OSD / GCS text)
//
// LoRa: half duplex. The FC answers a packet that has AQR_FLAG_REPLY set, right after it, with one
// telemetry packet; the TX asks for that every few packets and waits for it (AQR_REPLY_PERIOD_MS).
// nRF24: the telemetry goes back in the auto-acknowledge payload of every packet (no extra airtime).
// The radios' own CRC protects the TX -> FC packets; the link id keeps two transmitters apart.
#ifndef AQRADIO_PROTO_H
#define AQRADIO_PROTO_H
#include <stdint.h>
#include <string.h>

#define AQR_VERSION 4

// ---- LoRa (SX1276 / 77 / 78) ----
#define AQR_LORA_FREQ_HZ 433500000L
#define AQR_LORA_SF 7
#define AQR_LORA_BW_HZ 500000L
#define AQR_LORA_CR_DENOM 8          // 4/8
#define AQR_LORA_PREAMBLE 8
#define AQR_LORA_SYNC 0x12
#define AQR_LORA_MODEM_CONFIG1 0x98  // BW 500 kHz, CR 4/8, explicit header
#define AQR_LORA_MODEM_CONFIG2 0x74  // SF7, CRC on
#define AQR_PERIOD_MS 30             // control packet period (33 Hz; ~19.5 ms airtime at 22 bytes)
#define AQR_REPLY_PERIOD_MS 100      // a slot that waits for the FC's telemetry answer
#define AQR_REPLY_EVERY 4            // every 4th packet asks for an answer (LoRa)

// ---- nRF24L01+ ----
#define AQR_NRF_CHANNEL 20
#define AQR_NRF_ADDR {0xF0, 0xF0, 0xF0, 0xF0, 0xF0}  // 5 bytes, LSB first (RF24 0xF0F0F0F0F0)
#define AQR_NRF_PERIOD_MS 10         // 100 Hz, telemetry in every acknowledgement

// ---- packets ----
#define AQR_CONTROL 0x43   // 'C'
#define AQR_PARAM 0x53     // 'S'
#define AQR_TELEM 0x54     // 'T'
#define AQR_CONTROL_SIZE 22
#define AQR_PARAM_SIZE 28
#define AQR_TELEM_SIZE 32
#define AQR_CHANNELS 12
#define AQR_FLAG_REPLY 0x80   // answer this packet now (LoRa)

// param ops (TX -> FC) and answer status (FC -> TX, telemetry type 3)
#define AQR_OP_GET 1
#define AQR_OP_SET 2          // disarmed only
#define AQR_OP_SAVE 3         // write the settings to flash (disarmed only)
#define AQR_ST_OK 1
#define AQR_ST_ARMED 2        // refused: armed
#define AQR_ST_UNKNOWN 3      // no such parameter
#define AQR_ST_SAVED 4

#define AQR_T_STATUS 1
#define AQR_T_POSITION 2
#define AQR_T_PARAM 3
#define AQR_T_MESSAGE 4

// status flags (telemetry type 1, byte 5)
#define AQR_S_ARMED 0x01
#define AQR_S_FAILSAFE 0x02
#define AQR_S_GPS_FIX 0x04
#define AQR_S_HOME 0x08
#define AQR_S_POS_OK 0x10
#define AQR_S_ALT_OK 0x20

// telemetry layouts (little endian; bytes 0 'T', 1 type, 2 seq of the packet answered, 30-31 CRC16)
//  1 status    3 mode, 4 battery %, 5 flags (AQR_S_*), 6 volts x100 (u16), 7.., 8 amps x10 (i16),
//              10 mAh (u16), 12 sats, 13 -RSSI the FC hears (dBm, 0 unknown), 14 link quality %, 15 warnings
//              (AQR_W_*), 16 altitude dm (i16), 18 climb cm/s (i16), 20 roll ddeg (i16), 22 pitch ddeg (i16),
//              24 heading deg (u16), 26 home distance m (u16), 28 arming blockers (low 16 bits)
//  2 position  3 sats, 4 fix (0 none, 3 3D), 5 flags, 6 lat 1e-7 deg (i32), 10 lon (i32), 14 ground speed
//              cm/s (u16), 16 course ddeg (u16), 18 home distance m (u16), 20 home bearing deg (u16),
//              22 accuracy cm (u16), 24 altitude MSL dm (i16), 26 GPS solutions per second x10 (u8)
//  3 parameter 3 status (AQR_ST_*), 4 value x1000 (i32), 8 name[16], 24 min x100 (i16 / 0x7FFF), 26 max x100
//  4 message   3 message number, 4 text[26] (zero padded)
#define AQR_W_BAT_LOW 0x01
#define AQR_W_BAT_CRIT 0x02
#define AQR_W_ARM_BLOCKED 0x04
#define AQR_W_GPS_GLITCH 0x08
#define AQR_W_OTHER 0x10      // other warnings (see the OSD / configurator)
#define AQR_W_RX_LOST 0x20    // the FC is in RC failsafe

// nRF24 channel of a link id (2420-2476 MHz): two transmitters with other ids stay apart on the air too
#define aqrNrfChannel(id) (AQR_NRF_CHANNEL + ((id) & 7) * 8)

// FlightMode numbers of the firmware (src/bus/topics.h), for the TX display
#define AQR_MODE_NAMES {"ACRO", "ANGLE", "HORIZON", "ALTHOLD", "POSHOLD", "RTH", "MISSION", "LAND", "FAILSAFE", \
                        "TURTLE", "CRUISE", "AUTOTUNE", "GUIDED", "SMARTRTL", "BRAKE", "CIRCLE", "FLIP", "FOLLOW"}
#define AQR_MODE_COUNT 18

static inline uint16_t aqrU16(const uint8_t* b) { return (uint16_t)(b[0] | (b[1] << 8)); }
static inline int16_t aqrI16(const uint8_t* b) { return (int16_t)aqrU16(b); }
static inline uint32_t aqrU32(const uint8_t* b) {
  return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static inline int32_t aqrI32(const uint8_t* b) { return (int32_t)aqrU32(b); }
static inline void aqrPut16(uint8_t* b, uint16_t v) { b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); }
static inline void aqrPut32(uint8_t* b, uint32_t v) {
  for (int i = 0; i < 4; i++) b[i] = (uint8_t)(v >> (8 * i));
}
static inline uint16_t aqrCrc(const uint8_t* b, unsigned n) {  // CRC16-CCITT
  uint16_t c = 0xFFFF;
  for (unsigned i = 0; i < n; i++) {
    c ^= (uint16_t)b[i] << 8;
    for (int k = 0; k < 8; k++) c = (uint16_t)((c & 0x8000) ? (c << 1) ^ 0x1021 : (c << 1));
  }
  return c;
}

// 12 channels (microseconds, 988..3035 representable; 1000..2000 used) into 17 bytes, 11 bit each
static inline void aqrPackChannels(uint8_t* out, const uint16_t* us) {
  memset(out, 0, 17);
  for (int i = 0; i < AQR_CHANNELS; i++) {
    int v = (int)us[i] - 988;
    if (v < 0) v = 0;
    if (v > 2047) v = 2047;
    for (int k = 0; k < 11; k++)
      if (v & (1 << k)) {
        int bit = i * 11 + k;
        out[bit >> 3] |= (uint8_t)(1 << (bit & 7));
      }
  }
}
static inline void aqrUnpackChannels(const uint8_t* in, uint16_t* us) {
  for (int i = 0; i < AQR_CHANNELS; i++) {
    int v = 0;
    for (int k = 0; k < 11; k++) {
      int bit = i * 11 + k;
      if (in[bit >> 3] & (1 << (bit & 7))) v |= 1 << k;
    }
    us[i] = (uint16_t)(v + 988);
  }
}

// control packet: seq, flags, link id, channels -> 22 bytes
static inline void aqrBuildControl(uint8_t* p, uint8_t seq, uint8_t flags, uint8_t linkId, const uint16_t* us) {
  p[0] = AQR_CONTROL;
  p[1] = AQR_VERSION;
  p[2] = seq;
  p[3] = flags;
  p[4] = linkId;
  aqrPackChannels(p + 5, us);
}
// param packet: op, value (x1000), name -> 28 bytes
static inline void aqrBuildParam(uint8_t* p, uint8_t seq, uint8_t flags, uint8_t linkId, uint8_t op, int32_t valueX1000,
                                 const char* name) {
  memset(p, 0, AQR_PARAM_SIZE);
  p[0] = AQR_PARAM;
  p[1] = AQR_VERSION;
  p[2] = seq;
  p[3] = flags;
  p[4] = linkId;
  p[5] = op;
  aqrPut32(p + 6, (uint32_t)valueX1000);
  for (int i = 0; i < 16 && name && name[i]; i++) p[10 + i] = (uint8_t)name[i];
}
static inline void aqrSealTelem(uint8_t* t) { aqrPut16(t + 30, aqrCrc(t, 30)); }
static inline int aqrTelemValid(const uint8_t* t, unsigned n) {
  return n == AQR_TELEM_SIZE && t[0] == AQR_TELEM && aqrU16(t + 30) == aqrCrc(t, 30);
}

#endif
