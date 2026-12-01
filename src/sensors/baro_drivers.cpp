// AllQuad - barometer drivers (I2C): BMP280 / BME280, BMP388 / BMP390, BMP581 / BMP585, DPS310 / DPS368 /
// SPL06-001 / SPL07-003, MS5611 / MS5607, BMP085 / BMP180, LPS22HB / LPS22HH / LPS22DF
#define AQ_SENSOR_SIZE_OPT  // -Os on every target: start-up code, a few register reads per sample
#include "../common/size_opt.h"
#include "../hal/hal.h"
#include "sensors.h"

#include <stdint.h>

namespace drv {

static inline int16_t le16s(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }

// ------------------------------------------------------------------ BMP280 / BME280
class Bmp280 : public BaroDriver {
 public:
  bool init() override {
    static const uint8_t addrs[] = {0x76, 0x77};
    for (uint8_t a : addrs) {
      uint8_t id = 0;
      if (hal::i2cRead(a, 0xD0, &id, 1) && (id == 0x58 || id == 0x60)) { addr_ = a; bme_ = id == 0x60; break; }
    }
    if (!addr_) return false;
    uint8_t c[24];
    if (!hal::i2cRead(addr_, 0x88, c, 24)) return false;
    T1 = le16u(c + 0); T2 = le16s(c + 2); T3 = le16s(c + 4);
    P1 = le16u(c + 6); P2 = le16s(c + 8); P3 = le16s(c + 10); P4 = le16s(c + 12); P5 = le16s(c + 14);
    P6 = le16s(c + 16); P7 = le16s(c + 18); P8 = le16s(c + 20); P9 = le16s(c + 22);
    hal::i2cWrite(addr_, 0xF5, 0x08);  // standby 0.5 ms, IIR x4
    hal::i2cWrite(addr_, 0xF4, 0x53);  // temp x2, press x8, normal mode (~50 Hz)
    return true;
  }
  bool update(float& pa, float& tempC) override {
    uint8_t d[6];
    if (!hal::i2cRead(addr_, 0xF7, d, 6)) return false;
    int32_t adcP = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
    int32_t adcT = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
    if (adcP == 0x80000) return false;  // no measurement yet
    // Bosch datasheet floating point compensation
    double v1 = (adcT / 16384.0 - T1 / 1024.0) * T2;
    double v2 = (adcT / 131072.0 - T1 / 8192.0);
    v2 = v2 * v2 * T3;
    double tFine = v1 + v2;
    tempC = (float)(tFine / 5120.0);
    v1 = tFine / 2.0 - 64000.0;
    v2 = v1 * v1 * P6 / 32768.0;
    v2 = v2 + v1 * P5 * 2.0;
    v2 = v2 / 4.0 + P4 * 65536.0;
    v1 = (P3 * v1 * v1 / 524288.0 + P2 * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * P1;
    if (v1 == 0.0) return false;
    double p = 1048576.0 - adcP;
    p = (p - v2 / 4096.0) * 6250.0 / v1;
    v1 = P9 * p * p / 2147483648.0;
    v2 = p * P8 / 32768.0;
    p = p + (v1 + v2 + P7) / 16.0;
    pa = (float)p;
    return true;
  }
  const char* name() const override { return bme_ ? "BME280" : "BMP280"; }

 private:
  uint8_t addr_ = 0;
  bool bme_ = false;
  uint16_t T1, P1;
  int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;
};

// ------------------------------------------------------------------ BMP388 / BMP390
class Bmp388 : public BaroDriver {
 public:
  bool init() override {
    static const uint8_t addrs[] = {0x76, 0x77};
    for (uint8_t a : addrs) {
      uint8_t id = 0;
      if (hal::i2cRead(a, 0x00, &id, 1) && (id == 0x50 || id == 0x60)) { addr_ = a; is390_ = id == 0x60; break; }
    }
    if (!addr_) return false;
    hal::i2cWrite(addr_, 0x7E, 0xB6);  // soft reset
    hal::delayMs(10);
    uint8_t c[21];
    if (!hal::i2cRead(addr_, 0x31, c, 21)) return false;
    T1 = le16u(c + 0) * 256.0;                       // / 2^-8
    T2 = le16u(c + 2) / 1073741824.0;                // / 2^30
    T3 = (int8_t)c[4] / 281474976710656.0;           // / 2^48
    P1 = (le16s(c + 5) - 16384.0) / 1048576.0;       // (x - 2^14) / 2^20
    P2 = (le16s(c + 7) - 16384.0) / 536870912.0;     // (x - 2^14) / 2^29
    P3 = (int8_t)c[9] / 4294967296.0;                // / 2^32
    P4 = (int8_t)c[10] / 137438953472.0;             // / 2^37
    P5 = le16u(c + 11) * 8.0;                        // / 2^-3
    P6 = le16u(c + 13) / 64.0;                       // / 2^6
    P7 = (int8_t)c[15] / 256.0;                      // / 2^8
    P8 = (int8_t)c[16] / 32768.0;                    // / 2^15
    P9 = le16s(c + 17) / 281474976710656.0;          // / 2^48
    P10 = (int8_t)c[19] / 281474976710656.0;         // / 2^48
    P11 = (int8_t)c[20] / 36893488147419103232.0;    // / 2^65
    hal::i2cWrite(addr_, 0x1C, 0x03);  // OSR: press x8, temp x1
    hal::i2cWrite(addr_, 0x1D, 0x02);  // ODR 50 Hz
    hal::i2cWrite(addr_, 0x1F, 0x04);  // IIR coef 3
    hal::i2cWrite(addr_, 0x1B, 0x33);  // press + temp enabled, normal mode
    return true;
  }
  bool update(float& pa, float& tempC) override {
    uint8_t d[6];
    if (!hal::i2cRead(addr_, 0x04, d, 6)) return false;
    double uP = (double)((uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16));
    double uT = (double)((uint32_t)d[3] | ((uint32_t)d[4] << 8) | ((uint32_t)d[5] << 16));
    if (uP == 0) return false;
    double pd1 = uT - T1;
    double t = pd1 * T2 + pd1 * pd1 * T3;
    tempC = (float)t;
    double o1 = P5 + P6 * t + P7 * t * t + P8 * t * t * t;
    double o2 = uP * (P1 + P2 * t + P3 * t * t + P4 * t * t * t);
    double o3 = uP * uP * (P9 + P10 * t) + uP * uP * uP * P11;
    pa = (float)(o1 + o2 + o3);
    return true;
  }
  const char* name() const override { return is390_ ? "BMP390" : "BMP388"; }

 private:
  uint8_t addr_ = 0;
  bool is390_ = false;
  double T1, T2, T3, P1, P2, P3, P4, P5, P6, P7, P8, P9, P10, P11;
};

// ------------------------------------------------------------------ DPS310
class Dps310 : public BaroDriver {
 public:
  bool init() override {
    static const uint8_t addrs[] = {0x77, 0x76};
    for (uint8_t a : addrs) {
      uint8_t id = 0;
      if (!hal::i2cRead(a, 0x0D, &id, 1) || (id != 0x10 && id != 0x11)) continue;
      // read again 12 ms later: on a BMP388 at the same address 0x0D is SENSORTIME_1, a counter that
      // passes 0x10 / 0x11 for 10 ms every 2.56 s - a fixed boot time could land on it every time
      uint8_t id2 = 0;
      hal::delayMs(12);
      if (hal::i2cRead(a, 0x0D, &id2, 1) && id2 == id) { addr_ = a; spl07_ = id == 0x11; break; }
    }
    if (!addr_) return false;
    hal::i2cWrite(addr_, 0x0C, 0x09);  // soft reset
    hal::delayMs(40);
    uint8_t st = 0;
    for (int i = 0; i < 50; i++) {  // wait COEF_RDY + SENSOR_RDY
      hal::i2cRead(addr_, 0x08, &st, 1);
      if ((st & 0xC0) == 0xC0) break;
      hal::delayMs(5);
    }
    // coefficients in pieces of <= 9 bytes: some parts fail a longer I2C read (Betaflight)
    uint8_t c[22];
    const int n = spl07_ ? 22 : 18;
    for (int i = 0; i < n; i += 9)
      if (!hal::i2cRead(addr_, (uint8_t)(0x10 + i), c + i, (size_t)(n - i < 9 ? n - i : 9))) return false;
    c0 = sext(((uint32_t)c[0] << 4) | (c[1] >> 4), 12);
    c1 = sext((((uint32_t)c[1] & 0x0F) << 8) | c[2], 12);
    c00 = sext(((uint32_t)c[3] << 12) | ((uint32_t)c[4] << 4) | (c[5] >> 4), 20);
    c10 = sext((((uint32_t)c[5] & 0x0F) << 16) | ((uint32_t)c[6] << 8) | c[7], 20);
    c01 = sext(((uint32_t)c[8] << 8) | c[9], 16);
    c11 = sext(((uint32_t)c[10] << 8) | c[11], 16);
    c20 = sext(((uint32_t)c[12] << 8) | c[13], 16);
    c21 = sext(((uint32_t)c[14] << 8) | c[15], 16);
    c30 = sext(((uint32_t)c[16] << 8) | c[17], 16);
    c31 = c40 = 0;
    uint8_t src = 0;
    if (spl07_) {  // SPL07-003: two more pressure terms, no temperature-sensor selection / workaround
      c31 = sext(((uint32_t)c[18] << 4) | (c[19] >> 4), 12);
      c40 = sext((((uint32_t)c[19] & 0x0F) << 8) | c[20], 12);
    } else {
      hal::i2cRead(addr_, 0x28, &src, 1);  // COEF_SRCE: which temperature sensor
      // Infineon temperature-sensor workaround
      hal::i2cWrite(addr_, 0x0E, 0xA5);
      hal::i2cWrite(addr_, 0x0F, 0x96);
      hal::i2cWrite(addr_, 0x62, 0x02);
      hal::i2cWrite(addr_, 0x0E, 0x00);
      hal::i2cWrite(addr_, 0x0F, 0x00);
    }
    hal::i2cWrite(addr_, 0x06, 0x54);                 // PRS_CFG: 32 Hz, 16x oversampling
    hal::i2cWrite(addr_, 0x07, 0x50 | (src & 0x80));  // TMP_CFG: 32 Hz, 1x
    hal::i2cWrite(addr_, 0x09, 0x04);                 // CFG_REG: P_SHIFT (needed for >8x)
    hal::i2cWrite(addr_, 0x08, 0x07);                 // continuous P + T
    return true;
  }
  bool update(float& pa, float& tempC) override {
    uint8_t d[6];
    if (!hal::i2cRead(addr_, 0x00, d, 6)) return false;
    float pr = (float)sext(((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2], 24) / 253952.0f;
    float tr = (float)sext(((uint32_t)d[3] << 16) | ((uint32_t)d[4] << 8) | d[5], 24) / 524288.0f;
    tempC = c0 * 0.5f + c1 * tr;
    pa = c00 + pr * (c10 + pr * (c20 + pr * (c30 + pr * c40))) + tr * c01 + tr * pr * (c11 + pr * (c21 + pr * c31));
    return pa > 10000.0f;
  }
  const char* name() const override { return spl07_ ? "SPL07-003" : "DPS310/SPL06"; }

 private:
  static int32_t sext(uint32_t v, int bits) {
    uint32_t m = 1u << (bits - 1);
    v &= (1u << bits) - 1;
    return (int32_t)((v ^ m) - m);
  }
  uint8_t addr_ = 0;
  bool spl07_ = false;
  float c0, c1, c00, c10, c01, c11, c20, c21, c30, c31, c40;
};


// ------------------------------------------------------------------ MS5611 / MS5607 (TE)
// Command-based: D1 (pressure) and D2 (temperature) conversions alternate, one per update().
// The two parts share the PROM layout and have no ID; their compensation differs by a factor of two
// in OFF / SENS (MS5607: C2 x 2^17, C1 x 2^16). AUTO (kind 0): one conversion at start-up, worked out
// with the MS5611 formula - an MS5607 then reads exactly half the real pressure (< 600 hPa means a
// launch site above 4400 m for an MS5611), so it is taken for an MS5607. 1 = MS5611, 2 = MS5607 forced.
class Ms5611 : public BaroDriver {
 public:
  void setKind(uint8_t k) { kind_ = k; }
  bool init() override {
    static const uint8_t addrs[] = {0x77, 0x76};
    for (uint8_t a : addrs) {
      if (!hal::i2cProbe(a)) continue;
      hal::i2cCommand(a, 0x1E);  // reset
      hal::delayMs(4);
      bool ok = true, allZero = true;
      for (int i = 0; i < 8; i++) {
        uint8_t b[2];
        if (!hal::i2cRead(a, (uint8_t)(0xA0 + i * 2), b, 2)) { ok = false; break; }
        prom_[i] = (uint16_t)((b[0] << 8) | b[1]);
        if (prom_[i] != 0 && prom_[i] != 0xFFFF) allZero = false;
      }
      if (ok && !allZero && crc4(prom_) == (prom_[7] & 0x0F)) { addr_ = a; break; }
    }
    if (!addr_) return false;
    if (kind_ == 0) {  // which part: one blocking conversion pair (2 x 9 ms, at boot only)
      uint8_t b[3];
      hal::i2cCommand(addr_, 0x48);
      hal::delayMs(10);
      bool ok = hal::i2cRead(addr_, 0x00, b, 3);
      d1_ = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
      hal::i2cCommand(addr_, 0x58);
      hal::delayMs(10);
      ok = ok && hal::i2cRead(addr_, 0x00, b, 3);
      d2_ = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
      float pa = 0, t = 0;
      ms5607_ = false;
      kind_ = ok && compute(pa, t) && pa > 20000.0f && pa < 60000.0f ? 2 : 1;
    }
    ms5607_ = kind_ == 2;
    d1_ = d2_ = 0;
    hal::i2cCommand(addr_, 0x58);  // start D2 (temperature, OSR 4096)
    state_ = 0;
    return true;
  }
  bool update(float& pa, float& tempC) override {
    uint8_t b[3];
    if (!hal::i2cRead(addr_, 0x00, b, 3)) return false;  // ADC result of the last conversion
    uint32_t v = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    if (state_ == 0) { d2_ = v; hal::i2cCommand(addr_, 0x48); state_ = 1; return false; }
    d1_ = v;
    hal::i2cCommand(addr_, 0x58);
    state_ = 0;
    return compute(pa, tempC);
  }
  const char* name() const override { return ms5607_ ? "MS5607" : "MS5611"; }

  // datasheet first + second order compensation (MS5611-01BA03 / MS5607-02BA03)
  bool compute(float& pa, float& tempC) const {
    if (!d1_ || !d2_) return false;
    int64_t dT = (int64_t)d2_ - ((int64_t)prom_[5] << 8);
    int64_t temp = 2000 + (dT * prom_[6] >> 23);
    int64_t off, sens;
    if (ms5607_) {
      off = ((int64_t)prom_[2] << 17) + ((prom_[4] * dT) >> 6);
      sens = ((int64_t)prom_[1] << 16) + ((prom_[3] * dT) >> 7);
    } else {
      off = ((int64_t)prom_[2] << 16) + ((prom_[4] * dT) >> 7);
      sens = ((int64_t)prom_[1] << 15) + ((prom_[3] * dT) >> 8);
    }
    if (temp < 2000) {  // second order compensation
      int64_t t2 = (dT * dT) >> 31;
      int64_t d = (temp - 2000) * (temp - 2000);
      int64_t off2 = ms5607_ ? 61 * d / 16 : 5 * d / 2, sens2 = ms5607_ ? 2 * d : 5 * d / 4;
      if (temp < -1500) {
        int64_t d2 = (temp + 1500) * (temp + 1500);
        off2 += (ms5607_ ? 15 : 7) * d2;
        sens2 += ms5607_ ? 8 * d2 : 11 * d2 / 2;
      }
      temp -= t2; off -= off2; sens -= sens2;
    }
    int64_t p = ((((int64_t)d1_ * sens) >> 21) - off) >> 15;  // Pa
    pa = (float)p;
    tempC = temp / 100.0f;
    return true;
  }

  static uint8_t crc4(const uint16_t prom[8]) {
    uint16_t n[8];
    for (int i = 0; i < 8; i++) n[i] = prom[i];
    uint16_t rem = 0;
    n[7] &= 0xFF00;
    for (int cnt = 0; cnt < 16; cnt++) {
      rem ^= (cnt & 1) ? (uint16_t)(n[cnt >> 1] & 0x00FF) : (uint16_t)(n[cnt >> 1] >> 8);
      for (int bit = 8; bit > 0; bit--) rem = (rem & 0x8000) ? (uint16_t)((rem << 1) ^ 0x3000) : (uint16_t)(rem << 1);
    }
    return (uint8_t)((rem >> 12) & 0x0F);
  }

 private:
  uint8_t addr_ = 0;
  uint16_t prom_[8];
  uint32_t d1_ = 0, d2_ = 0;
  uint8_t state_ = 0, kind_ = 0;
  bool ms5607_ = false;
};

// ------------------------------------------------------------------ BMP581 / BMP585 (Bosch)
// Compensated output: temperature / 2^16 degC, pressure / 2^6 Pa. Normal mode 50 Hz, pressure x8 /
// temperature x1 oversampling (fits 50 Hz), IIR off (the estimator filters). Field positions from the
// Bosch BMP5 API (OSR_CONFIG: osr_t 2:0, osr_p 5:3, press_en 6; ODR_CONFIG: deep_dis 7, odr 6:2, mode 1:0).
class Bmp58x : public BaroDriver {
 public:
  bool init() override {
    static const uint8_t addrs[] = {0x47, 0x46};
    for (uint8_t a : addrs) {
      uint8_t id = 0;
      if (hal::i2cRead(a, 0x01, &id, 1) && (id == 0x50 || id == 0x51)) { addr_ = a; b585_ = id == 0x51; break; }
    }
    if (!addr_) return false;
    hal::i2cWrite(addr_, 0x7E, 0xB6);  // soft reset (2 ms)
    hal::delayMs(4);
    uint8_t st = 0;
    if (!hal::i2cRead(addr_, 0x28, &st, 1) || (st & 0x06) != 0x02) return false;  // NVM ready, no NVM error
    hal::i2cWrite(addr_, 0x31, 0x00);  // DSP_IIR: bypass
    hal::i2cWrite(addr_, 0x36, 0x40 | (3 << 3) | 0);  // OSR_CONFIG: pressure on, x8, temperature x1
    hal::i2cWrite(addr_, 0x37, 0x80 | (0x0F << 2) | 0x01);  // ODR_CONFIG: no deep standby, 50 Hz, normal
    return true;
  }
  bool update(float& pa, float& tempC) override {
    uint8_t d[6];
    if (!hal::i2cRead(addr_, 0x1D, d, 6)) return false;  // TEMP_DATA_XLSB .. PRESS_DATA_MSB
    int32_t t = (int32_t)(((uint32_t)d[2] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[0] << 8)) >> 8;
    uint32_t p = (uint32_t)d[3] | ((uint32_t)d[4] << 8) | ((uint32_t)d[5] << 16);
    tempC = (float)t / 65536.0f;
    pa = (float)p / 64.0f;
    return pa > 10000.0f;
  }
  const char* name() const override { return b585_ ? "BMP585" : "BMP581"; }

 private:
  uint8_t addr_ = 0;
  bool b585_ = false;
};

// ------------------------------------------------------------------ BMP085 / BMP180 (Bosch, legacy)
// Temperature (4.5 ms) and pressure (oversampling 2: 13.5 ms) conversions alternate, one per update()
// (20 ms apart): a new pressure every 40 ms, each with a fresh temperature. Integer datasheet formula.
class Bmp085 : public BaroDriver {
 public:
  bool init() override {
    uint8_t id = 0;
    if (!hal::i2cRead(ADDR, 0xD0, &id, 1) || id != 0x55) return false;
    uint8_t c[22];
    if (!hal::i2cRead(ADDR, 0xAA, c, 22)) return false;
    for (int i = 0; i < 22; i += 2) {  // no word may read 0x0000 / 0xFFFF
      uint16_t w = (uint16_t)((c[i] << 8) | c[i + 1]);
      if (w == 0 || w == 0xFFFF) return false;
    }
    ac1 = be16(c); ac2 = be16(c + 2); ac3 = be16(c + 4);
    ac4 = (uint16_t)((c[6] << 8) | c[7]); ac5 = (uint16_t)((c[8] << 8) | c[9]); ac6 = (uint16_t)((c[10] << 8) | c[11]);
    b1 = be16(c + 12); b2 = be16(c + 14); mc = be16(c + 18); md = be16(c + 20);
    hal::i2cWrite(ADDR, 0xF4, 0x2E);  // start temperature
    state_ = 0;
    return true;
  }
  bool update(float& pa, float& tempC) override {
    uint8_t b[3];
    if (state_ == 0) {
      if (!hal::i2cRead(ADDR, 0xF6, b, 2)) return false;
      ut_ = (b[0] << 8) | b[1];
      hal::i2cWrite(ADDR, 0xF4, 0x34 | (OSS << 6));  // start pressure
      state_ = 1;
      return false;
    }
    state_ = 0;
    if (!hal::i2cRead(ADDR, 0xF6, b, 3)) { hal::i2cWrite(ADDR, 0xF4, 0x2E); return false; }
    int32_t up = (int32_t)((((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) >> (8 - OSS));
    hal::i2cWrite(ADDR, 0xF4, 0x2E);  // next temperature
    int32_t x1 = ((ut_ - (int32_t)ac6) * (int32_t)ac5) >> 15;
    if (x1 + md == 0) return false;
    int32_t x2 = ((int32_t)mc * 2048) / (x1 + md);
    int32_t b5 = x1 + x2;
    tempC = (float)((b5 + 8) >> 4) / 10.0f;
    int32_t b6 = b5 - 4000;
    x1 = (b2 * ((b6 * b6) >> 12)) >> 11;
    x2 = (ac2 * b6) >> 11;
    int32_t x3 = x1 + x2;
    int32_t b3 = ((((int32_t)ac1 * 4 + x3) * (1 << OSS)) + 2) / 4;
    x1 = (ac3 * b6) >> 13;
    x2 = (b1 * ((b6 * b6) >> 12)) >> 16;
    x3 = ((x1 + x2) + 2) >> 2;
    uint32_t b4 = ((uint32_t)ac4 * (uint32_t)(x3 + 32768)) >> 15;
    uint32_t b7 = ((uint32_t)up - (uint32_t)b3) * (uint32_t)(50000 >> OSS);
    if (b4 == 0) return false;
    int32_t p = b7 < 0x80000000u ? (int32_t)((b7 * 2) / b4) : (int32_t)((b7 / b4) * 2);
    x1 = (p >> 8) * (p >> 8);
    x1 = (x1 * 3038) >> 16;
    x2 = (-7357 * p) >> 16;
    p += (x1 + x2 + 3791) >> 4;
    pa = (float)p;
    return pa > 10000.0f;
  }
  const char* name() const override { return "BMP085/BMP180"; }

 private:
  static constexpr uint8_t ADDR = 0x77, OSS = 2;
  int16_t ac1, ac2, ac3, b1, b2, mc, md;
  uint16_t ac4, ac5, ac6;
  int32_t ut_ = 0;
  uint8_t state_ = 0;
};

// ------------------------------------------------------------------ ST LPS22HB / LPS22HH / LPS22DF
// Pressure 24 bit / 4096 per hPa, temperature / 100 degC, from 0x28 (address auto-increment on by
// default). HB / HH: CTRL_REG1 = ODR 50 Hz, low-pass on, BDU. DF (other control map): CTRL_REG1 =
// ODR 50 Hz + 16x averaging, CTRL_REG2 = low-pass + BDU.
class Lps22 : public BaroDriver {
 public:
  bool init() override {
    static const uint8_t addrs[] = {0x5D, 0x5C};
    for (uint8_t a : addrs) {
      uint8_t id = 0;
      if (hal::i2cRead(a, 0x0F, &id, 1) && (id == 0xB1 || id == 0xB3 || id == 0xB4)) { addr_ = a; id_ = id; break; }
    }
    if (!addr_) return false;
    hal::i2cWrite(addr_, 0x11, 0x04);  // CTRL_REG2: SWRESET
    hal::delayMs(5);
    if (id_ == 0xB4) {
      hal::i2cWrite(addr_, 0x12, 0x01);              // CTRL_REG3: IF_ADD_INC
      hal::i2cWrite(addr_, 0x10, (5 << 3) | 0x02);   // CTRL_REG1: 50 Hz, AVG 16
      hal::i2cWrite(addr_, 0x11, 0x18);              // CTRL_REG2: EN_LPFP + BDU
    } else {
      hal::i2cWrite(addr_, 0x10, 0x40 | 0x08 | 0x02);  // CTRL_REG1: 50 Hz, EN_LPFP, BDU
    }
    return true;
  }
  bool update(float& pa, float& tempC) override {
    uint8_t d[5];
    if (!hal::i2cRead(addr_, 0x28, d, 5)) return false;
    int32_t p = (int32_t)(((uint32_t)d[2] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[0] << 8)) >> 8;
    pa = (float)p * (100.0f / 4096.0f);
    tempC = (float)(int16_t)(d[3] | (d[4] << 8)) / 100.0f;
    return pa > 10000.0f;
  }
  const char* name() const override { return id_ == 0xB4 ? "LPS22DF" : id_ == 0xB3 ? "LPS22HH" : "LPS22HB"; }

 private:
  uint8_t addr_ = 0, id_ = 0;
};

const uint8_t kBaroAddr[] = {0x76, 0x77, 0x46, 0x47, 0x5C, 0x5D};
const uint8_t kBaroAddrCount = sizeof(kBaroAddr);

namespace {
constexpr size_t kBaroSize = MaxSize<Bmp280, Bmp388, Bmp58x, Dps310, Ms5611, Bmp085, Lps22>::v;
DriverSlot<kBaroSize> baroSlot;

template <class T>
BaroDriver* tryBaro() {
  T* d = baroSlot.make<T, BaroDriver>();
  if (d->init()) return d;
  d->~T();
  return nullptr;
}
BaroDriver* tryMs(uint8_t kind) {
  Ms5611* d = baroSlot.make<Ms5611, BaroDriver>();
  d->setKind(kind);
  if (d->init()) return d;
  d->~Ms5611();
  return nullptr;
}
}  // namespace

BaroDriver* probeBaro(uint8_t hw) {
  switch (hw) {
    case BARO_NONE: return nullptr;
    case BARO_BMP280: return tryBaro<Bmp280>();
    case BARO_BMP388: return tryBaro<Bmp388>();
    case BARO_BMP58X: return tryBaro<Bmp58x>();
    case BARO_DPS310: return tryBaro<Dps310>();
    case BARO_MS5611: return tryMs(1);
    case BARO_MS5607: return tryMs(2);
    case BARO_BMP085: return tryBaro<Bmp085>();
    case BARO_LPS22: return tryBaro<Lps22>();
    default: break;
  }
  // AUTO: chips with an ID register first; the MS5611 / MS5607 last (no ID: validated by PROM CRC)
  BaroDriver* d = nullptr;
  if ((d = tryBaro<Dps310>()) || (d = tryBaro<Bmp388>()) || (d = tryBaro<Bmp280>()) || (d = tryBaro<Bmp58x>()))
    return d;
  if ((d = tryBaro<Lps22>()) || (d = tryBaro<Bmp085>())) return d;
  return tryMs(0);
}

}  // namespace drv
