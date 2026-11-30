// AllQuad - SX127x LoRa / nRF24L01+ receiver chip on the FC's SPI bus (see radio_rx.h)
#include "radio_rx.h"

#include <string.h>

#include "../hal/hal.h"
#include "aqradio_proto.h"

namespace drv {

using fc::RcInput;
using hal::SpiDev;

// ------------------------------------------------------------------ SX127x registers
namespace sx {
constexpr uint8_t FIFO = 0x00, OP_MODE = 0x01, FRF_MSB = 0x06, FRF_MID = 0x07, FRF_LSB = 0x08, PA_CONFIG = 0x09,
                  OCP = 0x0B, LNA = 0x0C, FIFO_ADDR_PTR = 0x0D, FIFO_TX_BASE = 0x0E, FIFO_RX_BASE = 0x0F,
                  FIFO_RX_CURRENT = 0x10, IRQ_FLAGS = 0x12, RX_NB_BYTES = 0x13, PKT_SNR = 0x19, PKT_RSSI = 0x1A,
                  MODEM_CONFIG1 = 0x1D, MODEM_CONFIG2 = 0x1E, PREAMBLE_MSB = 0x20, PREAMBLE_LSB = 0x21,
                  PAYLOAD_LEN = 0x22, MODEM_CONFIG3 = 0x26, DETECT_OPT = 0x31, ERRATA_36 = 0x36,
                  DETECT_THRESH = 0x37, ERRATA_3A = 0x3A, SYNC_WORD = 0x39, VERSION = 0x42;
constexpr uint8_t MODE_LORA = 0x80, SLEEP = 0x00, STDBY = 0x01, TX = 0x03, RX_CONT = 0x05;
constexpr uint8_t IRQ_RX_DONE = 0x40, IRQ_CRC_ERR = 0x20, IRQ_TX_DONE = 0x08;
}  // namespace sx

// one SPI transfer; after a failure (bus timeout) nothing more goes out until poll() starts over, so a
// broken bus costs one HAL timeout per 2 s instead of one per register
bool RadioRx::xfer(const uint8_t* tx, uint8_t* rx, size_t n) {
  if (spiErr_) {
    if (rx) memset(rx, 0, n);
    return false;
  }
  if (hal::spiTransfer(SpiDev::RADIO, tx, rx, n)) return true;
  spiErr_ = true;
  if (rx) memset(rx, 0, n);
  return false;
}

uint8_t RadioRx::sxRead(uint8_t reg) {
  uint8_t tx[2] = {(uint8_t)(reg & 0x7F), 0}, rx[2] = {0, 0};
  xfer(tx, rx, 2);
  return rx[1];
}
void RadioRx::sxWrite(uint8_t reg, uint8_t v) {
  uint8_t tx[2] = {(uint8_t)(reg | 0x80), v};
  xfer(tx, nullptr, 2);
}
void RadioRx::sxReadBuf(uint8_t reg, uint8_t* b, int n) {
  uint8_t tx[40] = {(uint8_t)(reg & 0x7F)}, rx[40];
  if (n > 39) n = 39;
  xfer(tx, rx, (size_t)n + 1);
  memcpy(b, rx + 1, (size_t)n);
}
void RadioRx::sxWriteBuf(uint8_t reg, const uint8_t* b, int n) {
  uint8_t tx[40];
  if (n > 39) n = 39;
  tx[0] = (uint8_t)(reg | 0x80);
  memcpy(tx + 1, b, (size_t)n);
  xfer(tx, nullptr, (size_t)n + 1);
}

bool RadioRx::loraInit() {
  if (sxRead(sx::VERSION) != 0x12) return false;  // SX1276 / 77 / 78 all report 0x12
  sxWrite(sx::OP_MODE, sx::SLEEP);                // LoRa mode can only be selected in sleep
  sxWrite(sx::OP_MODE, sx::MODE_LORA | sx::SLEEP);
  uint32_t frf = (uint32_t)(((uint64_t)AQR_LORA_FREQ_HZ << 19) / 32000000ull);
  sxWrite(sx::FRF_MSB, (uint8_t)(frf >> 16));
  sxWrite(sx::FRF_MID, (uint8_t)(frf >> 8));
  sxWrite(sx::FRF_LSB, (uint8_t)frf);
  uint8_t p = power_ < 2 ? 2 : power_ > 17 ? 17 : power_;
  sxWrite(sx::PA_CONFIG, (uint8_t)(0x80 | (p - 2)));  // PA_BOOST pin (the Ra-02 / SX1278 modules use it)
  sxWrite(sx::OCP, 0x2B);                            // 100 mA current limit
  sxWrite(sx::LNA, 0x23);                            // max gain, LNA boost
  sxWrite(sx::FIFO_TX_BASE, 0);
  sxWrite(sx::FIFO_RX_BASE, 0);
  sxWrite(sx::MODEM_CONFIG1, AQR_LORA_MODEM_CONFIG1);
  sxWrite(sx::MODEM_CONFIG2, AQR_LORA_MODEM_CONFIG2);
  sxWrite(sx::MODEM_CONFIG3, 0x04);  // AGC on, no low-data-rate optimisation (SF7)
  sxWrite(sx::PREAMBLE_MSB, 0);
  sxWrite(sx::PREAMBLE_LSB, AQR_LORA_PREAMBLE);
  sxWrite(sx::SYNC_WORD, AQR_LORA_SYNC);
  sxWrite(sx::DETECT_OPT, 0xC3);     // SF7-12 detection settings
  sxWrite(sx::DETECT_THRESH, 0x0A);
  sxWrite(sx::ERRATA_36, 0x02);      // errata 2.1: 500 kHz bandwidth sensitivity, 410-525 MHz
  sxWrite(sx::ERRATA_3A, 0x7F);
  sxWrite(sx::OP_MODE, sx::MODE_LORA | sx::STDBY);
  sxWrite(sx::IRQ_FLAGS, 0xFF);
  sxWrite(sx::OP_MODE, sx::MODE_LORA | sx::RX_CONT);
  txing_ = false;
  return sxRead(sx::MODEM_CONFIG1) == AQR_LORA_MODEM_CONFIG1;
}

bool RadioRx::loraPoll(uint32_t now, bool armed, RcInput& rc) {
  if (txing_) {  // telemetry on the air: back to receiving once it is out
    uint8_t f = sxRead(sx::IRQ_FLAGS);
    if ((f & sx::IRQ_TX_DONE) || now - txStartMs_ > 60) {
      sxWrite(sx::IRQ_FLAGS, 0xFF);
      sxWrite(sx::OP_MODE, sx::MODE_LORA | sx::RX_CONT);
      txing_ = false;
      if (f & sx::IRQ_TX_DONE) txCount_++;
    }
    return false;
  }
  uint8_t f = sxRead(sx::IRQ_FLAGS);
  if (!(f & sx::IRQ_RX_DONE)) {
    // once a second: the chip still set up (a brown-out / ESD reset puts it back to FSK standby)
    if (now - checkMs_ > 1000) {
      checkMs_ = now;
      if (sxRead(sx::OP_MODE) != (sx::MODE_LORA | sx::RX_CONT)) present_ = loraInit();
    }
    return false;
  }
  sxWrite(sx::IRQ_FLAGS, 0xFF);
  if (f & sx::IRQ_CRC_ERR) return false;
  int n = sxRead(sx::RX_NB_BYTES);
  sxWrite(sx::FIFO_ADDR_PTR, sxRead(sx::FIFO_RX_CURRENT));
  if (n <= 0 || n > 32) return false;
  uint8_t p[32];
  sxReadBuf(sx::FIFO, p, n);
  int rssi = -164 + sxRead(sx::PKT_RSSI);
  int8_t snr = (int8_t)sxRead(sx::PKT_SNR);
  if (snr < 0) rssi += snr / 4;
  rssi_ = rssi;
  AqrLink::Result r = link_.handle(p, n, rssi, now, armed, rc);
  if (r != AqrLink::IGNORED) lastRxMs_ = now;
  if (r != AqrLink::IGNORED && link_.replyWanted()) {  // the transmitter listens now: answer
    uint8_t t[AQR_TELEM_SIZE];
    link_.buildTelemetry(t, now);
    sxWrite(sx::OP_MODE, sx::MODE_LORA | sx::STDBY);
    sxWrite(sx::FIFO_ADDR_PTR, 0);
    sxWriteBuf(sx::FIFO, t, AQR_TELEM_SIZE);
    sxWrite(sx::PAYLOAD_LEN, AQR_TELEM_SIZE);
    sxWrite(sx::IRQ_FLAGS, 0xFF);
    sxWrite(sx::OP_MODE, sx::MODE_LORA | sx::TX);
    txing_ = true;
    txStartMs_ = now;
  }
  return r == AqrLink::CONTROL;
}

// ------------------------------------------------------------------ nRF24L01+
namespace nrf {
constexpr uint8_t CONFIG = 0x00, EN_AA = 0x01, EN_RXADDR = 0x02, SETUP_AW = 0x03, SETUP_RETR = 0x04, RF_CH = 0x05,
                  RF_SETUP = 0x06, STATUS = 0x07, RX_ADDR_P0 = 0x0A, RX_PW_P0 = 0x11, FIFO_STATUS = 0x17,
                  DYNPD = 0x1C, FEATURE = 0x1D;
constexpr uint8_t R_RX_PL_WID = 0x60, R_RX_PAYLOAD = 0x61, FLUSH_TX = 0xE1, FLUSH_RX = 0xE2, W_ACK_PAYLOAD_P0 = 0xA8,
                  ACTIVATE = 0x50, NOP = 0xFF, W_REGISTER = 0x20;
constexpr uint8_t ST_RX_DR = 0x40, FIFO_RX_EMPTY = 0x01;
}  // namespace nrf

uint8_t RadioRx::nrfCmd(uint8_t cmd, const uint8_t* tx, uint8_t* rx, int n) {
  uint8_t t[34], r[34];
  if (n > 33) n = 33;
  t[0] = cmd;
  if (tx) memcpy(t + 1, tx, (size_t)n);
  else memset(t + 1, 0xFF, (size_t)n);
  if (!xfer(t, r, (size_t)n + 1)) return 0;
  if (rx) memcpy(rx, r + 1, (size_t)n);
  return r[0];
}

bool RadioRx::nrfInit() {
  hal::radioPin(false);  // CE low: standby while setting up
  nrfWriteReg(nrf::CONFIG, 0x0C);  // CRC 2 bytes, powered down
  nrfWriteReg(nrf::SETUP_AW, 0x03);  // 5-byte addresses
  uint8_t ch = (uint8_t)aqrNrfChannel(id_);
  nrfWriteReg(nrf::RF_CH, ch);
  if (spiErr_ || nrfReadReg(nrf::SETUP_AW) != 0x03 || nrfReadReg(nrf::RF_CH) != ch) return false;  // no chip
  nrfWriteReg(nrf::RF_SETUP, 0x26);  // 250 kbit/s, 0 dBm (the module's maximum)
  nrfWriteReg(nrf::EN_AA, 0x01);     // auto-acknowledge on pipe 0: the telemetry rides in it
  nrfWriteReg(nrf::EN_RXADDR, 0x01);
  nrfWriteReg(nrf::SETUP_RETR, 0x00);
  const uint8_t addr[5] = AQR_NRF_ADDR;
  nrfCmd((uint8_t)(nrf::W_REGISTER | nrf::RX_ADDR_P0), addr, nullptr, 5);
  nrfWriteReg(nrf::RX_PW_P0, 32);
  nrfWriteReg(nrf::FEATURE, 0x06);  // dynamic payload length + payload in the acknowledgement
  if (nrfReadReg(nrf::FEATURE) != 0x06) {  // nRF24L01 (non +) / clones: features locked until ACTIVATE
    uint8_t k = 0x73;
    nrfCmd(nrf::ACTIVATE, &k, nullptr, 1);
    nrfWriteReg(nrf::FEATURE, 0x06);
  }
  nrfWriteReg(nrf::DYNPD, 0x01);
  nrfCmd(nrf::FLUSH_RX);
  nrfCmd(nrf::FLUSH_TX);
  nrfWriteReg(nrf::STATUS, 0x70);
  nrfWriteReg(nrf::CONFIG, 0x0F);  // power up, receiver
  hal::delayMs(2);                 // power-down -> standby: 1.5 ms
  nrfLoadAck(0);
  hal::radioPin(true);             // CE high: listening
  return true;
}

void RadioRx::nrfLoadAck(uint32_t now) {
  uint8_t t[AQR_TELEM_SIZE];
  link_.buildTelemetry(t, now);
  nrfCmd(nrf::FLUSH_TX);
  nrfCmd(nrf::W_ACK_PAYLOAD_P0, t, nullptr, AQR_TELEM_SIZE);
}

bool RadioRx::nrfPoll(uint32_t now, bool armed, RcInput& rc) {
  uint8_t st = nrfCmd(nrf::NOP);
  if (!(st & nrf::ST_RX_DR) && (nrfReadReg(nrf::FIFO_STATUS) & nrf::FIFO_RX_EMPTY)) {
    if (now - checkMs_ > 1000) {  // still set up (brown-out / loose wire)
      checkMs_ = now;
      if (nrfReadReg(nrf::RF_CH) != (uint8_t)aqrNrfChannel(id_)) present_ = nrfInit();  // reset: RF_CH back to 2
    }
    return false;
  }
  bool got = false, any = false;
  for (int k = 0; k < 3; k++) {
    if (nrfReadReg(nrf::FIFO_STATUS) & nrf::FIFO_RX_EMPTY) break;
    uint8_t w = 0;
    nrfCmd(nrf::R_RX_PL_WID, nullptr, &w, 1);
    if (w == 0 || w > 32) { nrfCmd(nrf::FLUSH_RX); break; }  // corrupt length (datasheet: flush)
    uint8_t p[32];
    nrfCmd(nrf::R_RX_PAYLOAD, nullptr, p, w);
    AqrLink::Result r = link_.handle(p, w, 0, now, armed, rc);
    if (r != AqrLink::IGNORED) { lastRxMs_ = now; any = true; }
    got |= r == AqrLink::CONTROL;
  }
  nrfWriteReg(nrf::STATUS, 0x70);
  if (any) {  // the acknowledgement of the next packet carries fresh telemetry
    nrfLoadAck(now);
    txCount_++;
  }
  return got;
}

// ------------------------------------------------------------------ common
bool RadioRx::begin(uint8_t kind, uint8_t linkId, uint8_t powerDbm, uint32_t nowMs) {
  kind_ = kind == 1 ? LORA : kind == 2 ? NRF24 : NONE;
  id_ = linkId;
  power_ = powerDbm;
  link_.begin(linkId);
  present_ = false;
  retryMs_ = nowMs;
  if (kind_ == NONE || !hal::spiHasDevice(SpiDev::RADIO)) return false;
  hal::spiSetSpeed(SpiDev::RADIO, 8000000);  // both chips: 10 MHz max
  if (kind_ == LORA && hal::radioPin(false)) {  // SX127x reset pulse
    hal::delayMs(1);
    hal::radioPin(true);
    hal::delayMs(6);
  }
  present_ = (kind_ == LORA ? loraInit() : nrfInit()) && !spiErr_;
  spiErr_ = false;
  return present_;
}

bool RadioRx::poll(uint32_t nowMs, bool armed, RcInput& rc) {
  if (kind_ == NONE) return false;
  if (spiErr_) {  // the bus failed: drop the chip, look again in 2 s
    spiErr_ = false;
    present_ = false;
    retryMs_ = nowMs;
    return false;
  }
  if (!present_) {  // not found (yet): look again every 2 s, without the reset pulse
    if (nowMs - retryMs_ < 2000 || !hal::spiHasDevice(SpiDev::RADIO)) return false;
    retryMs_ = nowMs;
    present_ = (kind_ == LORA ? loraInit() : nrfInit()) && !spiErr_;
    spiErr_ = false;
    if (!present_) return false;
  }
  return kind_ == LORA ? loraPoll(nowMs, armed, rc) : nrfPoll(nowMs, armed, rc);
}

}  // namespace drv
