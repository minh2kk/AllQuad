// AllQuad - IMU drivers
//   SPI : ICM-45686 / 45605; ICM-42688-P / 42686-P / 42622-P / 42605, IIM-42652 / 42653;
//         MPU6000 / 6500 / 9250 / 9255, ICM-20601 / 20602 / 20608-G / 20689;
//         BMI088 (separate gyro / accel chip selects), BMI160, BMI270, BMI323;
//         LSM6DS3 / DSL / DSO / DSR, ISM330DHCX / DLC, ASM330LHH; LSM6DSV16X / 32X
//   I2C : MPU6050 (fallback)
// Every probe reads the chip's ID register first and only then resets / configures it, so a missing chip
// costs one register read (no reset delays at boot for chips that are not there).
#define AQ_SENSOR_SIZE_OPT  // -Os on every target: start-up code, a few register reads per sample
#include "../common/size_opt.h"
#include "../hal/hal.h"
#include "bmi270_config.h"
#include "sensors.h"

#include <string.h>

namespace drv {

using hal::SpiDev;

static uint8_t rd(SpiDev d, uint8_t reg, bool dummy = false) {
  uint8_t v = 0;
  hal::spiRead(d, reg, &v, 1, dummy);
  return v;
}

// ------------------------------------------------------------------ InvenSense ICM-456xx
// ICM-45686 / ICM-45605 (register map differs from ICM-426xx: no bank switching,
// WHO_AM_I at 0x72, little-endian data from 0x00). Reference: Betaflight accgyro_spi_icm456xx.c
class Icm456xx : public ImuDriver {
 public:
  bool init(uint16_t loopHz) override {
    hal::spiSetSpeed(dev_, 1000000);
    uint8_t who = rd(dev_, 0x72);
    if (who != 0xE9 && who != 0xE5) return false;
    hal::spiWrite(dev_, 0x7F, 0x02);  // REG_MISC2: soft reset
    for (int i = 0; i < 20; i++) {           // reset bit self-clears (max ~20 ms)
      hal::delayMs(1);
      if (!(rd(dev_, 0x7F) & 0x02)) break;
    }
    hal::spiWrite(dev_, 0x10, 0x00);  // PWR_MGMT0: sensors off
    who = 0;
    for (int i = 0; i < 5 && who != 0xE9 && who != 0xE5; i++) {
      hal::delayMs(1);
      who = rd(dev_, 0x72);
    }
    if (who == 0xE9) name_ = "ICM-45686";
    else if (who == 0xE5) name_ = "ICM-45605";
    else return false;
    hal::spiWrite(dev_, 0x10, 0x0F);  // PWR_MGMT0: gyro + accel low-noise
    hal::delayMs(1);
    hal::spiWrite(dev_, 0x1B, 0x10 | 0x05);  // ACCEL_CONFIG0: 16 g, 1.6 kHz
    hal::delayMs(10);
    // GYRO_CONFIG0: 2000 dps, ODR 1.6 kHz (1 kHz loop) / 3.2 kHz (2 kHz loop) / 6.4 kHz (4 kHz+)
    hal::spiWrite(dev_, 0x1C, 0x10 | (loopHz >= 4000 ? 0x03 : loopHz >= 2000 ? 0x04 : 0x05));
    hal::delayMs(35);
    hal::spiSetSpeed(dev_, 12000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[12];
    if (!hal::spiRead(dev_, 0x00, b, 12)) return false;  // ACCEL_DATA_X1_UI .. GYRO_DATA_Z0_UI
    acc = toFrd(le16(b + 0), le16(b + 2), le16(b + 4)) * ACC_16G;
    gyro = toFrd(le16(b + 6), le16(b + 8), le16(b + 10)) * GYRO_2000DPS;
    return true;
  }
  const char* name() const override { return name_; }

  // Betaflight setup: gyro 6.4 kHz, DRDY on INT1 (pulsed, push-pull, active high). The loop takes every
  // N-th sample; the chip's UI low-pass (an IREG register) keeps everything above the loop's Nyquist out.
  uint32_t enableDataReady(uint16_t loopHz, uint8_t* divider) override {
    const uint32_t odr = 6400;
    uint32_t div = (odr + loopHz / 2) / loopHz;  // 1 kHz -> 6 (1067 Hz), 2 kHz -> 3 (2133 Hz)
    if (div < 1) div = 1;
    if (div > 32) div = 32;
    uint32_t loop = odr / div;
    // UI LPF bandwidth ODR/4..ODR/32 = 1600/800/400/200 Hz: the widest one below 0.45 x loop rate
    uint8_t bw = 4;
    if (1600 * 100 <= loop * 45) bw = 1;
    else if (800 * 100 <= loop * 45) bw = 2;
    else if (400 * 100 <= loop * 45) bw = 3;
    hal::spiSetSpeed(dev_, 1000000);
    uint8_t lpf = 0;
    bool ok = iregRead(0xA4AC, lpf) && iregWrite(0xA4AC, (uint8_t)((lpf & ~0x07) | bw));
    hal::spiWrite(dev_, 0x1C, 0x10 | 0x03);  // GYRO_CONFIG0: 2000 dps, 6.4 kHz
    hal::delayMs(35);                                // gyro start-up after an ODR change
    hal::spiWrite(dev_, 0x18, 0x01);          // INT1_CONFIG2: pulsed, push-pull, active high
    hal::spiWrite(dev_, 0x16, 0x04);          // INT1_CONFIG0: data ready
    hal::spiSetSpeed(dev_, 12000000);
    (void)ok;  // without the LPF the loop still works, only with the chip's default (wider) filter
    *divider = (uint8_t)div;
    return odr;
  }

 private:
  // Indirect registers (Betaflight icm456xx_read/write_ireg): wait for IREG_DONE, then the address
  // (and data) as one burst from 0x7C; accesses at least 4 us apart.
  bool iregReady() {
    for (int i = 0; i < 5; i++) {
      if (rd(dev_, 0x7F) & 0x01) return true;
      hal::delayMs(1);
    }
    return false;
  }
  bool iregWrite(uint16_t addr, uint8_t v) {
    if (!iregReady()) return false;
    const uint8_t b[4] = {0x7C, (uint8_t)(addr >> 8), (uint8_t)addr, v};
    bool ok = hal::spiWriteRaw(dev_, b, 4);
    hal::delayMs(1);
    return ok;
  }
  bool iregRead(uint16_t addr, uint8_t& v) {
    if (!iregReady()) return false;
    const uint8_t b[3] = {0x7C, (uint8_t)(addr >> 8), (uint8_t)addr};
    if (!hal::spiWriteRaw(dev_, b, 3)) return false;
    hal::delayMs(1);
    bool ok = hal::spiRead(dev_, 0x7E, &v, 1);
    hal::delayMs(1);
    return ok;
  }
  const char* name_ = "ICM-456xx";
};

// ------------------------------------------------------------------ InvenSense ICM-426xx
// FS_SEL (bits 7:5 of GYRO_CONFIG0 / ACCEL_CONFIG0): 0 = 2000 dps / 16 g on the 42605 / 42622-P /
// 42688-P / IIM-42652; the 42686-P and IIM-42653 have double the range there (4000 dps / 32 g). The
// 42686-P is run at FS_SEL 1 (2000 dps / 16 g, as Betaflight); the IIM-42653 at its native 4000 / 32.
class Icm426xx : public ImuDriver {
 public:
  bool init(uint16_t loopHz) override {
    hal::spiSetSpeed(dev_, 1000000);
    hal::spiWrite(dev_, 0x76, 0x00);  // bank 0 (WHO_AM_I lives there)
    uint8_t who = rd(dev_, 0x75);
    fs_ = 0;
    gScale_ = GYRO_2000DPS;
    aScale_ = ACC_16G;
    switch (who) {
      case 0x47: name_ = "ICM-42688-P"; break;
      case 0x42: name_ = "ICM-42605"; break;
      case 0x46: name_ = "ICM-42622-P"; break;
      case 0x6F: name_ = "IIM-42652"; break;
      case 0x44: name_ = "ICM-42686-P"; fs_ = 1; break;
      case 0x56: name_ = "IIM-42653"; gScale_ = 2.0f * GYRO_2000DPS; aScale_ = 2.0f * ACC_16G; break;
      default: return false;
    }
    hal::spiWrite(dev_, 0x11, 0x01);  // soft reset
    hal::delayMs(2);
    hal::spiWrite(dev_, 0x76, 0x00);
    uint8_t odr = loopHz >= 2000 ? 0x05 : 0x06;  // 2 kHz / 1 kHz
    hal::spiWrite(dev_, 0x4F, (uint8_t)((fs_ << 5) | odr));  // GYRO_CONFIG0
    hal::spiWrite(dev_, 0x50, (uint8_t)((fs_ << 5) | odr));  // ACCEL_CONFIG0
    hal::spiWrite(dev_, 0x52, 0x11);      // UI filter BW ODR/4
    hal::spiWrite(dev_, 0x4E, 0x0F);      // gyro + accel low-noise
    hal::delayMs(50);
    hal::spiSetSpeed(dev_, 10000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[12];
    if (!hal::spiRead(dev_, 0x1F, b, 12)) return false;
    acc = toFrd(be16(b + 0), be16(b + 2), be16(b + 4)) * aScale_;
    gyro = toFrd(be16(b + 6), be16(b + 8), be16(b + 10)) * gScale_;
    return true;
  }
  // Gyro 8 kHz, UI data ready on INT1 (Betaflight: pulsed, push-pull, active high, 8 us pulse, no
  // de-assert time, async reset off - required at ODR >= 4 kHz). Accel 1 kHz (aligned with the gyro).
  uint32_t enableDataReady(uint16_t loopHz, uint8_t* divider) override {
    const uint32_t odr = 8000;
    uint32_t div = (odr + loopHz / 2) / loopHz;  // 1 kHz -> 8, 2 kHz -> 4
    if (div < 1) div = 1;
    if (div > 32) div = 32;
    uint32_t loop = odr / div;
    // GYRO_UI_FILT_BW: 4 = ODR/10 (800 Hz), 6 = ODR/20 (400 Hz), 7 = ODR/40 (200 Hz)
    uint8_t bw = 800 * 100 <= loop * 45 ? 4 : 400 * 100 <= loop * 45 ? 6 : 7;
    hal::spiSetSpeed(dev_, 1000000);
    hal::spiWrite(dev_, 0x4E, 0x00);         // sensors off while reconfiguring
    hal::delayMs(1);
    hal::spiWrite(dev_, 0x4F, (uint8_t)((fs_ << 5) | 0x03));  // GYRO_CONFIG0: 8 kHz
    hal::spiWrite(dev_, 0x50, (uint8_t)((fs_ << 5) | 0x06));  // ACCEL_CONFIG0: 1 kHz
    hal::spiWrite(dev_, 0x52, (uint8_t)(0x10 | bw));
    hal::spiWrite(dev_, 0x14, 0x03);         // INT_CONFIG: INT1 pulsed, push-pull, active high
    hal::spiWrite(dev_, 0x63, 0x00);         // INT_CONFIG0: DRDY clears on status read
    hal::spiWrite(dev_, 0x65, 0x08);         // INT_SOURCE0: UI data ready -> INT1
    uint8_t c1 = rd(dev_, 0x64);             // INT_CONFIG1
    hal::spiWrite(dev_, 0x64, (uint8_t)((c1 & ~0x10) | 0x60));
    hal::spiWrite(dev_, 0x4E, 0x0F);         // gyro + accel low-noise
    hal::delayMs(50);
    hal::spiSetSpeed(dev_, 10000000);
    *divider = (uint8_t)div;
    return odr;
  }
  const char* name() const override { return name_; }

 private:
  const char* name_ = "ICM-426xx";
  uint8_t fs_ = 0;
  float gScale_ = GYRO_2000DPS, aScale_ = ACC_16G;
};

// ------------------------------------------------------------------ MPU6000 / 6500 family (SPI)
// ICM-20601: the "high range" part - its FS codes are one step up (code 2 = 2000 dps / 16 g).
class MpuSpi : public ImuDriver {
 public:
  bool init(uint16_t) override {
    hal::spiSetSpeed(dev_, 1000000);
    uint8_t who = rd(dev_, 0x75);
    switch (who) {
      case 0x68: name_ = "MPU6000"; break;
      case 0x70: name_ = "MPU6500"; break;
      case 0x71: name_ = "MPU9250"; break;
      case 0x73: name_ = "MPU9255"; break;
      case 0x12: name_ = "ICM-20602"; break;
      case 0x98: name_ = "ICM-20689"; break;
      case 0xAF: name_ = "ICM-20608-G"; break;
      case 0xAC: name_ = "ICM-20601"; break;
      default: return false;
    }
    hal::spiWrite(dev_, 0x6B, 0x80);  // PWR_MGMT_1: reset
    hal::delayMs(100);
    hal::spiWrite(dev_, 0x68, 0x07);  // SIGNAL_PATH_RESET
    hal::delayMs(100);
    if (rd(dev_, 0x75) != who) return false;
    hal::spiWrite(dev_, 0x6B, 0x01);  // PLL clock
    hal::delayMs(10);
    hal::spiWrite(dev_, 0x6A, 0x10);  // disable I2C
    hal::spiWrite(dev_, 0x19, 0x00);  // no sample divider
    hal::spiWrite(dev_, 0x1A, 0x01);  // DLPF 188 Hz (gyro ODR 1 kHz)
    uint8_t fs = who == 0xAC ? 0x10 : 0x18;
    hal::spiWrite(dev_, 0x1B, fs);    // 2000 dps
    hal::spiWrite(dev_, 0x1C, fs);    // 16 g
    if (who != 0x68) hal::spiWrite(dev_, 0x1D, 0x01);  // ACCEL_CONFIG2: 218 Hz
    hal::delayMs(20);
    hal::spiSetSpeed(dev_, who == 0x68 ? 10000000 : 8000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[14];
    if (!hal::spiRead(dev_, 0x3B, b, 14)) return false;
    acc = toFrd(be16(b + 0), be16(b + 2), be16(b + 4)) * ACC_16G;
    gyro = toFrd(be16(b + 8), be16(b + 10), be16(b + 12)) * GYRO_2000DPS;
    return true;
  }
  const char* name() const override { return name_; }

 private:
  const char* name_ = "MPU";
};

// ------------------------------------------------------------------ Bosch BMI088
// Gyro on SpiDev::IMU, accelerometer on SpiDev::IMU2. The accelerometer returns a
// dummy byte before data on SPI reads.
class Bmi088 : public ImuDriver {
 public:
  bool init(uint16_t loopHz) override {
    if (!hal::spiHasDevice(SpiDev::IMU2)) return false;
    hal::spiSetSpeed(SpiDev::IMU, 1000000);
    hal::spiSetSpeed(SpiDev::IMU2, 1000000);
    uint8_t id = rd(SpiDev::IMU2, 0x00, true);  // rising CS edge switches accel to SPI
    hal::delayMs(1);
    id = rd(SpiDev::IMU2, 0x00, true);
    if (id != 0x1E && id != 0x1A) return false;      // BMI088 / BMI090L
    if (rd(SpiDev::IMU, 0x00) != 0x0F) return false;
    // accelerometer
    hal::spiWrite(SpiDev::IMU2, 0x7E, 0xB6);  // soft reset
    hal::delayMs(2);
    rd(SpiDev::IMU2, 0x00, true);
    hal::spiWrite(SpiDev::IMU2, 0x7C, 0x00);  // ACC_PWR_CONF active
    hal::delayMs(1);
    hal::spiWrite(SpiDev::IMU2, 0x7D, 0x04);  // ACC_PWR_CTRL on
    hal::delayMs(5);
    hal::spiWrite(SpiDev::IMU2, 0x41, 0x03);  // ACC_RANGE 24 g
    hal::spiWrite(SpiDev::IMU2, 0x40, 0xAC);  // ACC_CONF normal BW, 1600 Hz
    // gyroscope
    hal::spiWrite(SpiDev::IMU, 0x14, 0xB6);   // soft reset
    hal::delayMs(30);
    hal::spiWrite(SpiDev::IMU, 0x0F, 0x00);   // 2000 dps
    hal::spiWrite(SpiDev::IMU, 0x10, loopHz >= 2000 ? 0x01 : 0x02);  // ODR 2000/1000 Hz
    hal::spiWrite(SpiDev::IMU, 0x11, 0x00);   // normal power
    hal::delayMs(30);
    hal::spiSetSpeed(SpiDev::IMU, 10000000);
    hal::spiSetSpeed(SpiDev::IMU2, 10000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t g[6], a[6];
    if (!hal::spiRead(SpiDev::IMU, 0x02, g, 6)) return false;
    if (!hal::spiRead(SpiDev::IMU2, 0x12, a, 6, true)) return false;
    gyro = toFrd(le16(g), le16(g + 2), le16(g + 4)) * (fc::DEG2RAD / 16.384f);
    acc = toFrd(le16(a), le16(a + 2), le16(a + 4)) * (24.0f * fc::GRAVITY / 32768.0f);
    return true;
  }
  const char* name() const override { return "BMI088"; }
};

// ------------------------------------------------------------------ Bosch BMI160
// Starts in I2C mode: a rising chip-select edge (any read) switches it to SPI. No dummy byte on reads.
// Gyro 3.2 kHz with its digital filter by loop rate (OSR4 at 1 kHz, OSR2 at 2 kHz+, as Betaflight's
// default), accelerometer 800 Hz OSR2. Data: gyro X..Z then accel X..Z from 0x0C.
class Bmi160 : public ImuDriver {
 public:
  bool init(uint16_t loopHz) override {
    hal::spiSetSpeed(dev_, 1000000);
    rd(dev_, 0x7F);  // CS edge: SPI mode
    hal::delayMs(1);
    if (rd(dev_, 0x00) != 0xD1) return false;
    hal::spiWrite(dev_, 0x7E, 0xB6);  // soft reset (back to I2C mode)
    hal::delayMs(10);
    rd(dev_, 0x7F);
    hal::delayMs(1);
    hal::spiWrite(dev_, 0x7E, 0x11);  // accelerometer normal mode (3.8 ms)
    hal::delayMs(5);
    hal::spiWrite(dev_, 0x7E, 0x15);  // gyro normal mode (up to 80 ms)
    hal::delayMs(81);
    if ((rd(dev_, 0x03) & 0x3C) != 0x14) return false;  // PMU_STATUS: both normal
    hal::spiWrite(dev_, 0x40, 0x1B);  // ACC_CONF: OSR2, 800 Hz
    hal::spiWrite(dev_, 0x41, 0x0C);  // ACC_RANGE: 16 g
    hal::spiWrite(dev_, 0x42, (uint8_t)((loopHz >= 2000 ? 0x10 : 0x00) | 0x0D));  // GYR_CONF: 3.2 kHz
    hal::spiWrite(dev_, 0x43, 0x00);  // GYR_RANGE: 2000 dps
    hal::delayMs(10);
    hal::spiSetSpeed(dev_, 10000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[12];
    if (!hal::spiRead(dev_, 0x0C, b, 12)) return false;
    gyro = toFrd(le16(b), le16(b + 2), le16(b + 4)) * GYRO_2000DPS;
    acc = toFrd(le16(b + 6), le16(b + 8), le16(b + 10)) * ACC_16G;
    return true;
  }
  const char* name() const override { return "BMI160"; }
};

// ------------------------------------------------------------------ Bosch BMI270
// SPI reads return one dummy byte first (like the BMI088 accelerometer). Needs its 328-byte feature
// configuration uploaded after every reset (Bosch "maximum FIFO" image, bmi270_config.h). Gyro 3.2 kHz,
// filter by loop rate as the BMI160; accelerometer 800 Hz OSR2, high performance (Betaflight values).
class Bmi270 : public ImuDriver {
 public:
  bool init(uint16_t loopHz) override {
    hal::spiSetSpeed(dev_, 1000000);
    rd(dev_, 0x00, true);  // CS edge: SPI mode
    hal::delayMs(1);
    if (rd(dev_, 0x00, true) != 0x24) return false;
    hal::spiWrite(dev_, 0x7E, 0xB6);  // soft reset (back to I2C mode)
    hal::delayMs(5);
    rd(dev_, 0x00, true);
    hal::delayMs(1);
    hal::spiWrite(dev_, 0x7C, 0x00);  // PWR_CONF: advanced power save off (needed for the upload)
    hal::delayMs(1);
    hal::spiWrite(dev_, 0x59, 0x00);  // INIT_CTRL: prepare the upload
    if (!hal::spiWriteRaw(dev_, kBmi270Config, sizeof(kBmi270Config))) return false;  // INIT_DATA burst
    hal::spiWrite(dev_, 0x59, 0x01);  // INIT_CTRL: done
    bool ok = false;
    for (int i = 0; i < 15 && !ok; i++) {  // INTERNAL_STATUS: 1 = initialised (<= 20 ms)
      hal::delayMs(5);
      ok = (rd(dev_, 0x21, true) & 0x0F) == 0x01;
    }
    if (!ok) return false;
    hal::spiWrite(dev_, 0x40, 0x9B);  // ACC_CONF: high performance, OSR2, 800 Hz
    hal::spiWrite(dev_, 0x41, 0x03);  // ACC_RANGE: 16 g
    // GYR_CONF: filter + noise performance, OSR4 (1 kHz loop) / OSR2 (2 kHz+), 3.2 kHz
    hal::spiWrite(dev_, 0x42, (uint8_t)(0xC0 | (loopHz >= 2000 ? 0x10 : 0x00) | 0x0D));
    hal::spiWrite(dev_, 0x43, 0x08);  // GYR_RANGE: 2000 dps (+ OIS range bit, as Betaflight)
    hal::spiWrite(dev_, 0x7C, 0x02);  // PWR_CONF: FIFO self-wake, no power save
    hal::spiWrite(dev_, 0x7D, 0x0E);  // PWR_CTRL: gyro, accel, temperature on
    hal::delayMs(50);                 // gyro start-up 45 ms
    hal::spiSetSpeed(dev_, 10000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[12];
    if (!hal::spiRead(dev_, 0x0C, b, 12, true)) return false;  // accel X..Z, gyro X..Z
    acc = toFrd(le16(b), le16(b + 2), le16(b + 4)) * ACC_16G;
    gyro = toFrd(le16(b + 6), le16(b + 8), le16(b + 10)) * (fc::DEG2RAD / 16.384f);
    return true;
  }
  const char* name() const override { return "BMI270"; }
};

// ------------------------------------------------------------------ Bosch BMI323
// 16-bit registers (two bytes each, LSB first); SPI reads return one dummy byte, then the words.
// Starts in I2C mode: a rising chip-select edge (a read) selects SPI, again after the soft reset
// (0xDEAF to CMD). No configuration upload. Field layout from the Bosch BMI323 Sensor API (bmi3_defs.h):
// ACC_CONF / GYR_CONF = odr 3:0, range 6:4, bw 7 (1 = ODR/4), avg 10:8, mode 14:12 (7 high performance).
// Gyro 1.6 kHz (1 kHz loop) / 3.2 kHz (2 kHz+) at ODR/4 (400 / 800 Hz, below the loop's Nyquist),
// accelerometer 800 Hz at ODR/4. Data: accel X..Z (0x03-0x05) then gyro X..Z (0x06-0x08).
class Bmi323 : public ImuDriver {
 public:
  bool init(uint16_t loopHz) override {
    hal::spiSetSpeed(dev_, 1000000);
    uint8_t id[2];
    hal::spiRead(dev_, 0x00, id, 2, true);  // CS edge: SPI mode
    hal::delayMs(1);
    if (!hal::spiRead(dev_, 0x00, id, 2, true) || id[0] != 0x43) return false;
    write16(0x7E, 0xDEAF);  // CMD: soft reset (1.5 ms)
    hal::delayMs(3);
    hal::spiRead(dev_, 0x00, id, 2, true);  // back to SPI after the reset
    if (!hal::spiRead(dev_, 0x00, id, 2, true) || id[0] != 0x43) return false;
    uint8_t err[2] = {0xFF, 0xFF};
    if (!hal::spiRead(dev_, 0x01, err, 2, true) || (err[0] & 0x01)) return false;  // ERR_REG: fatal error
    write16(0x20, (uint16_t)(0x7000 | 0x0080 | (3 << 4) | 0x0B));  // ACC_CONF: high perf, ODR/4, 16 g, 800 Hz
    write16(0x21, (uint16_t)(0x7000 | 0x0080 | (4 << 4) | (loopHz >= 2000 ? 0x0D : 0x0C)));  // GYR_CONF: 2000 dps
    hal::delayMs(50);  // gyro start-up
    uint16_t g = 0;
    uint8_t r[2];
    if (hal::spiRead(dev_, 0x21, r, 2, true)) g = (uint16_t)(r[0] | (r[1] << 8));
    if ((g & 0x7000) != 0x7000) return false;  // configuration not taken
    hal::spiSetSpeed(dev_, 10000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[12];
    if (!hal::spiRead(dev_, 0x03, b, 12, true)) return false;
    acc = toFrd(le16(b), le16(b + 2), le16(b + 4)) * ACC_16G;
    gyro = toFrd(le16(b + 6), le16(b + 8), le16(b + 10)) * (fc::DEG2RAD / 16.384f);
    return true;
  }
  const char* name() const override { return "BMI323"; }

 private:
  void write16(uint8_t reg, uint16_t v) {
    const uint8_t b[3] = {reg, (uint8_t)v, (uint8_t)(v >> 8)};
    hal::spiWriteRaw(dev_, b, 3);
  }
};

// ------------------------------------------------------------------ ST LSM6DSx / ISM330 / ASM330
class Lsm6 : public ImuDriver {
 public:
  bool init(uint16_t) override {
    hal::spiSetSpeed(dev_, 1000000);
    uint8_t who = rd(dev_, 0x0F);
    if (who == 0x6C) name_ = "LSM6DSO";
    else if (who == 0x6B) name_ = "LSM6DSR/ISM330DHCX";
    else if (who == 0x6A) name_ = "LSM6DSL";
    else if (who == 0x69) name_ = "LSM6DS3";
    else return false;
    hal::spiWrite(dev_, 0x12, 0x01);  // CTRL3_C: SW reset
    hal::delayMs(10);
    hal::spiWrite(dev_, 0x12, 0x44);  // BDU + auto-increment
    hal::spiWrite(dev_, 0x10, 0x84);  // CTRL1_XL: 1.66 kHz, 16 g
    hal::spiWrite(dev_, 0x11, 0x8C);  // CTRL2_G: 1.66 kHz, 2000 dps
    hal::delayMs(20);
    hal::spiSetSpeed(dev_, 10000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[12];
    if (!hal::spiRead(dev_, 0x22, b, 12)) return false;  // OUTX_L_G .. OUTZ_H_A
    gyro = toFrd(le16(b), le16(b + 2), le16(b + 4)) * (0.070f * fc::DEG2RAD);
    acc = toFrd(le16(b + 6), le16(b + 8), le16(b + 10)) * (0.000488f * fc::GRAVITY);
    return true;
  }
  const char* name() const override { return name_; }

 private:
  const char* name_ = "LSM6";
};

// ------------------------------------------------------------------ ST LSM6DSV16X / 32X
// A different register map from the LSM6DSx: full scales in CTRL6 / CTRL8, filters in CTRL7 / CTRL9.
// Same WHO_AM_I (0x70) for both; after reset CTRL8 bit 2 reads 1 on the 32X (double range, Betaflight).
// Gyro 7.68 kHz with LPF1 (~280 Hz), accelerometer 960 Hz with LPF2 at ODR/4. Output as the LSM6DSx.
class Lsm6dsv : public ImuDriver {
 public:
  bool init(uint16_t) override {
    hal::spiSetSpeed(dev_, 1000000);
    if (rd(dev_, 0x0F) != 0x70) return false;
    // reset: both sensors powered down first (an MCU-only reset may have left them running)
    hal::spiWrite(dev_, 0x10, (uint8_t)(rd(dev_, 0x10) & 0xF0));
    hal::spiWrite(dev_, 0x11, (uint8_t)(rd(dev_, 0x11) & 0xF0));
    hal::spiWrite(dev_, 0x12, 0x04);  // CTRL3: IF_INC, BDU off (a dropped reset shows up below)
    hal::delayMs(1);
    hal::spiWrite(dev_, 0x12, 0x01);  // CTRL3: SW_RESET
    bool done = false;
    for (int i = 0; i < 20 && !done; i++) {
      hal::delayMs(1);
      done = (rd(dev_, 0x12) & 0x41) == 0x40;  // reset bit clear, BDU back to its reset value 1
    }
    if (!done || rd(dev_, 0x0F) != 0x70) return false;
    is32_ = (rd(dev_, 0x17) & 0x04) != 0;
    name_ = is32_ ? "LSM6DSV32X" : "LSM6DSV16X";
    hal::spiWrite(dev_, 0x12, 0x44);                              // CTRL3: BDU + IF_INC
    hal::spiWrite(dev_, 0x17, (uint8_t)((is32_ ? 0x04 : 0) | 0x03));  // CTRL8: 16 g (32 g on 32X), LPF2 ODR/4
    hal::spiWrite(dev_, 0x18, 0x08);                              // CTRL9: LPF2_XL_EN
    hal::spiWrite(dev_, 0x15, is32_ ? 0x0C : 0x04);               // CTRL6: 2000 dps (4000 on 32X), LPF1 BW 0
    hal::spiWrite(dev_, 0x16, 0x01);                              // CTRL7: LPF1_G_EN
    hal::spiWrite(dev_, 0x11, 0x0C);                              // CTRL2: gyro high performance, 7.68 kHz
    hal::spiWrite(dev_, 0x10, 0x09);                              // CTRL1: accel high performance, 960 Hz
    hal::delayMs(70);
    hal::spiSetSpeed(dev_, 10000000);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[12];
    if (!hal::spiRead(dev_, 0x22, b, 12)) return false;  // OUTX_L_G .. OUTZ_H_A
    float k = is32_ ? 2.0f : 1.0f;
    gyro = toFrd(le16(b), le16(b + 2), le16(b + 4)) * (k * 0.070f * fc::DEG2RAD);
    acc = toFrd(le16(b + 6), le16(b + 8), le16(b + 10)) * (k * 0.000488f * fc::GRAVITY);
    return true;
  }
  const char* name() const override { return name_; }

 private:
  const char* name_ = "LSM6DSV";
  bool is32_ = false;
};

// ------------------------------------------------------------------ MPU6050 (I2C)
class Mpu6050 : public ImuDriver {
 public:
  bool init(uint16_t) override {
    static const uint8_t addrs[] = {0x68, 0x69};
    for (uint8_t a : addrs) {
      uint8_t who = 0;
      if (hal::i2cRead(a, 0x75, &who, 1) && (who == 0x68 || who == 0x72 || who == 0x70)) { addr_ = a; break; }
    }
    if (!addr_) return false;
    hal::i2cWrite(addr_, 0x6B, 0x80);
    hal::delayMs(100);
    hal::i2cWrite(addr_, 0x6B, 0x01);
    hal::i2cWrite(addr_, 0x19, 0x00);
    hal::i2cWrite(addr_, 0x1A, 0x02);
    hal::i2cWrite(addr_, 0x1B, 0x18);
    hal::i2cWrite(addr_, 0x1C, 0x18);
    hal::delayMs(20);
    return true;
  }
  bool read(Vec3& gyro, Vec3& acc) override {
    uint8_t b[14];
    if (!hal::i2cRead(addr_, 0x3B, b, 14)) return false;
    acc = toFrd(be16(b + 0), be16(b + 2), be16(b + 4)) * ACC_16G;
    gyro = toFrd(be16(b + 8), be16(b + 10), be16(b + 12)) * GYRO_2000DPS;
    return true;
  }
  const char* name() const override { return "MPU6050 (I2C)"; }

 private:
  uint8_t addr_ = 0;
};

// ------------------------------------------------------------------ probing
namespace {
constexpr size_t kImuSize = MaxSize<Icm456xx, Icm426xx, MpuSpi, Bmi088, Bmi160, Bmi270, Bmi323, Lsm6, Lsm6dsv, Mpu6050>::v;

// build T in the slot, keep it when it finds its chip
template <class T>
ImuDriver* tryImu(DriverSlot<kImuSize>& slot, SpiDev dev, uint16_t hz) {
  T* d = slot.make<T, ImuDriver>();
  d->setDev(dev);
  if (d->init(hz)) return d;
  d->~T();
  return nullptr;
}

ImuDriver* probeFamily(DriverSlot<kImuSize>& slot, uint8_t hw, SpiDev dev, uint16_t hz) {
  switch (hw) {
    case IMU_BMI088: return dev == SpiDev::IMU ? tryImu<Bmi088>(slot, dev, hz) : nullptr;
    case IMU_ICM456: return tryImu<Icm456xx>(slot, dev, hz);
    case IMU_ICM426: return tryImu<Icm426xx>(slot, dev, hz);
    case IMU_LSM6DSV: return tryImu<Lsm6dsv>(slot, dev, hz);
    case IMU_LSM6: return tryImu<Lsm6>(slot, dev, hz);
    case IMU_MPU: return tryImu<MpuSpi>(slot, dev, hz);
    case IMU_BMI270: return tryImu<Bmi270>(slot, dev, hz);
    case IMU_BMI160: return tryImu<Bmi160>(slot, dev, hz);
    case IMU_BMI323: return tryImu<Bmi323>(slot, dev, hz);
    case IMU_MPU6050: return dev == SpiDev::IMU ? tryImu<Mpu6050>(slot, dev, hz) : nullptr;
  }
  return nullptr;
}
// AUTO order: chips with their ID in a dedicated register first; the BMI160 / BMI270 (ID at 0x00, read
// after a chip-select toggle) after the ones a stray 0x00 read could not mistake; I2C last
const uint8_t kAutoOrder[] = {IMU_BMI088, IMU_ICM456, IMU_ICM426, IMU_LSM6DSV, IMU_LSM6, IMU_MPU,
                              IMU_BMI270, IMU_BMI323, IMU_BMI160, IMU_MPU6050};
}  // namespace

ImuDriver* probeImu(uint16_t loopHz, uint8_t hw) {
  static DriverSlot<kImuSize> slot;
  if (hw != IMU_AUTO && hw < IMU_HW_COUNT) return probeFamily(slot, hw, SpiDev::IMU, loopHz);
  for (uint8_t f : kAutoOrder)
    if (ImuDriver* d = probeFamily(slot, f, SpiDev::IMU, loopHz)) return d;
  return nullptr;
}

// Second IMU on the IMU2 chip select (ArduPilot IMU redundancy). Not with a BMI088 as the first
// chip: its accelerometer uses that chip select.
ImuDriver* probeImu2(uint16_t loopHz, const ImuDriver* first) {
  if (!hal::spiHasDevice(SpiDev::IMU2) || (first && !strcmp(first->name(), "BMI088"))) return nullptr;
  static DriverSlot<kImuSize> slot;
  for (uint8_t f : kAutoOrder)
    if (ImuDriver* d = probeFamily(slot, f, SpiDev::IMU2, loopHz)) return d;
  return nullptr;
}

Vec3 applyAlign(const Vec3& in, fc::Align a) {
  uint8_t idx = (uint8_t)a;
  Vec3 v = in;
  if (idx >= 4) { v.y = -v.y; v.z = -v.z; idx -= 4; }
  switch (idx) {
    case 1: return Vec3(-v.y, v.x, v.z);
    case 2: return Vec3(-v.x, -v.y, v.z);
    case 3: return Vec3(v.y, -v.x, v.z);
    default: return v;
  }
}

}  // namespace drv
