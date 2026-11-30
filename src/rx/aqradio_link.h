// AllQuad - link layer of the TX/ hand-held transmitter (protocol in aqradio_proto.h), radio chip
// independent: packets in, RcInput / parameter answers / telemetry out. The radio drivers (radio_rx)
// only move bytes; this is what the host tests drive.
#pragma once
#include <stdint.h>

#include "../bus/topics.h"

namespace drv {

class AqrLink {
 public:
  enum Result : uint8_t { IGNORED = 0, CONTROL, PARAM };
  void begin(uint8_t linkId) { *this = AqrLink(); id_ = linkId; }
  // one packet as the radio delivered it (its own CRC already checked); rssi in dBm (0 = unknown).
  // CONTROL: rc holds the new channels. armed: parameter writes are refused while armed.
  Result handle(const uint8_t* p, int n, int rssi, uint32_t nowMs, bool armed, fc::RcInput& rc);
  bool replyWanted() const { return reply_; }  // LoRa: the last packet asked for an answer
  uint8_t lastSeq() const { return seq_; }
  // next telemetry packet (32 bytes, sealed) from the bus topics: a parameter answer first, then a new
  // FC message, otherwise status / position in turn
  void buildTelemetry(uint8_t* out, uint32_t nowMs);
  uint8_t linkQuality() const { return (uint8_t)(lq_ + 0.5f); }
  uint32_t packets() const { return packets_; }
  uint32_t rejected() const { return rejected_; }  // wrong version / link id / size

 private:
  void paramOp(const uint8_t* p, bool armed);
  uint8_t id_ = 0, seq_ = 0;
  bool reply_ = false, seqKnown_ = false;
  float lq_ = 0;
  int rssi_ = 0;
  uint32_t packets_ = 0, rejected_ = 0;
  uint8_t turn_ = 0;
  // parameter answer waiting to go out
  bool paramPending_ = false;
  uint8_t paramStatus_ = 0;
  int32_t paramValue_ = 0;
  int16_t paramMin_ = 0, paramMax_ = 0;
  char paramName_[17] = {};
  // FC messages
  uint32_t msgSeq_ = 0;
  uint8_t msgNo_ = 0;
  bool msgInit_ = false;
};

}  // namespace drv
