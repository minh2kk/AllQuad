// AllQuad - radio chip on the FC's own SPI bus for the TX/ hand-held transmitter (rx_radio):
// SX1276/77/78 LoRa (433 MHz) or nRF24L01+ (2.4 GHz). Polled from the io task every 2 ms: a couple of
// register reads when nothing arrived, no interrupt pin. The link layer (aqradio_link) does the rest.
//
// LoRa is half duplex: after a packet that asks for it the chip turns round, sends one telemetry
// packet (~26 ms on the air) and goes back to receiving. nRF24: the telemetry rides in the hardware
// acknowledgement of every packet, loaded ahead into the chip's TX FIFO.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "../bus/topics.h"
#include "aqradio_link.h"

namespace drv {

class RadioRx {
 public:
  enum Kind : uint8_t { NONE = 0, LORA = 1, NRF24 = 2 };
  // kind from rx_radio; false when the chip is not there (begin again later: it retries by itself in poll)
  bool begin(uint8_t kind, uint8_t linkId, uint8_t powerDbm, uint32_t nowMs);
  // true when new channels are in rc
  bool poll(uint32_t nowMs, bool armed, fc::RcInput& rc);
  bool present() const { return present_; }
  Kind kind() const { return kind_; }
  const AqrLink& link() const { return link_; }
  uint32_t telemetrySent() const { return txCount_; }
  int lastRssi() const { return rssi_; }

 private:
  bool xfer(const uint8_t* tx, uint8_t* rx, size_t n);
  // SX127x
  bool loraInit();
  bool loraPoll(uint32_t now, bool armed, fc::RcInput& rc);
  uint8_t sxRead(uint8_t reg);
  void sxWrite(uint8_t reg, uint8_t v);
  void sxReadBuf(uint8_t reg, uint8_t* b, int n);
  void sxWriteBuf(uint8_t reg, const uint8_t* b, int n);
  // nRF24
  bool nrfInit();
  bool nrfPoll(uint32_t now, bool armed, fc::RcInput& rc);
  uint8_t nrfCmd(uint8_t cmd, const uint8_t* tx = nullptr, uint8_t* rx = nullptr, int n = 0);
  void nrfWriteReg(uint8_t reg, uint8_t v) { nrfCmd((uint8_t)(0x20 | reg), &v, nullptr, 1); }
  uint8_t nrfReadReg(uint8_t reg) {
    uint8_t v = 0;
    nrfCmd(reg, nullptr, &v, 1);
    return v;
  }
  void nrfLoadAck(uint32_t now);

  AqrLink link_;
  Kind kind_ = NONE;
  uint8_t id_ = 0, power_ = 10;
  bool present_ = false, txing_ = false, spiErr_ = false;
  uint32_t retryMs_ = 0, txStartMs_ = 0, lastRxMs_ = 0, checkMs_ = 0;
  uint32_t txCount_ = 0;
  int rssi_ = 0;
};

}  // namespace drv
