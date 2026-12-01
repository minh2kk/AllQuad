// AllQuad - magnetometer drivers (I2C): QMC5883L, QMC5883P, HMC5883L / HMC5983, IST8310, IST8308, LIS3MDL,
// LIS2MDL / IIS2MDC, MMC5983MA, RM3100
//
// Axes: the result is FRD for the chip lying flat with its marking as the drivers assume; mag_align turns
// it for the way the module is mounted. A rotation cannot fix a mirrored frame, so the chips whose raw
// axes are left-handed (IST8310, IST8308, LIS2MDL: ArduPilot "flip Z to conform to right-hand rule",
// Betaflight "left-handed frame") have one axis turned here; the others are right-handed. Signs follow
// ArduPilot's drivers (its sensor frame = this FRD with y, z negated, as for the QMC5883P / LIS3MDL).
#define AQ_SENSOR_SIZE_OPT  // -Os on every target: start-up code, a few register reads per sample
#include "../common/size_opt.h"
#include "../hal/hal.h"
#include "sensors.h"

namespace drv {

class Qmc5883l : public MagDriver {
 public:
  bool init() override {
    uint8_t id = 0;
    if (!hal::i2cRead(ADDR, 0x0D, &id, 1) || id != 0xFF) return false;
    hal::i2cWrite(ADDR, 0x0A, 0x80);  // soft reset
    hal::delayMs(10);
    hal::i2cWrite(ADDR, 0x0B, 0x01);  // SET/RESET period
    hal::i2cWrite(ADDR, 0x09, 0x1D);  // OSR 512, 8 G, 200 Hz, continuous
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[6];
    if (!hal::i2cRead(ADDR, 0x00, b, 6)) return false;
    float x = (int16_t)(b[0] | (b[1] << 8));
    float y = (int16_t)(b[2] | (b[3] << 8));
    float z = (int16_t)(b[4] | (b[5] << 8));
    f = Vec3(x, -y, -z) * (1.0f / 3000.0f);  // ~gauss
    return true;
  }
  const char* name() const override { return "QMC5883L"; }

 private:
  static constexpr uint8_t ADDR = 0x0D;
};

class Hmc5883l : public MagDriver {
 public:
  bool init() override {
    uint8_t id[3];
    if (!hal::i2cRead(ADDR, 0x0A, id, 3) || id[0] != 'H' || id[1] != '4' || id[2] != '3') return false;
    hal::i2cWrite(ADDR, 0x00, 0x78);  // 8 samples averaged, 75 Hz
    hal::i2cWrite(ADDR, 0x01, 0x20);  // +-1.3 Ga
    hal::i2cWrite(ADDR, 0x02, 0x00);  // continuous
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[6];
    if (!hal::i2cRead(ADDR, 0x03, b, 6)) return false;  // X, Z, Y (big endian)
    float x = (int16_t)((b[0] << 8) | b[1]);
    float z = (int16_t)((b[2] << 8) | b[3]);
    float y = (int16_t)((b[4] << 8) | b[5]);
    f = Vec3(x, -y, -z) * (1.0f / 1090.0f);
    return true;
  }
  const char* name() const override { return "HMC5883L"; }

 private:
  static constexpr uint8_t ADDR = 0x1E;
};

// QMC5883P (address 0x2C, chip id 0x80) - a different chip from the QMC5883L.
// Reference: ArduPilot AP_Compass_QMC5883P, Adafruit_QMC5883P
class Qmc5883p : public MagDriver {
 public:
  bool init() override {
    uint8_t id = 0;
    if (!hal::i2cRead(ADDR, 0x00, &id, 1) || id != 0x80) return false;
    hal::i2cWrite(ADDR, 0x0B, 0x80);  // CONF2: soft reset
    hal::delayMs(5);
    hal::i2cWrite(ADDR, 0x06, 0x29);  // axis sign setting required for continuous mode (datasheet 7.2)
    hal::i2cWrite(ADDR, 0x0B, 0x08);  // CONF2: +-8 gauss
    hal::i2cWrite(ADDR, 0x0A, 0x0B);  // CONF1: continuous, 100 Hz, OSR 8
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[6];
    if (!hal::i2cRead(ADDR, 0x01, b, 6)) return false;  // X, Y, Z little-endian
    float x = (int16_t)(b[0] | (b[1] << 8)), y = (int16_t)(b[2] | (b[3] << 8)), z = (int16_t)(b[4] | (b[5] << 8));
    f = Vec3(x, -y, -z) * (1.0f / 3750.0f);  // 3750 LSB/gauss at +-8 G
    return true;
  }
  const char* name() const override { return "QMC5883P"; }

 private:
  static constexpr uint8_t ADDR = 0x2C;
};

// IST8310: single-measurement mode, re-triggered after every read
class Ist8310 : public MagDriver {
 public:
  bool init() override {
    static const uint8_t addrs[] = {0x0E, 0x0C};
    for (uint8_t a : addrs) {
      uint8_t id = 0;
      if (hal::i2cRead(a, 0x00, &id, 1) && id == 0x10) { addr_ = a; break; }
    }
    if (!addr_) return false;
    hal::i2cWrite(addr_, 0x0B, 0x01);  // CNTL2 soft reset
    hal::delayMs(10);
    hal::i2cWrite(addr_, 0x41, 0x24);  // 16x averaging x/y and z
    hal::i2cWrite(addr_, 0x42, 0xC0);  // pulse duration (datasheet recommended)
    hal::i2cWrite(addr_, 0x0A, 0x01);  // first single measurement
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[6];
    if (!hal::i2cRead(addr_, 0x03, b, 6)) return false;
    hal::i2cWrite(addr_, 0x0A, 0x01);  // trigger next
    float x = (int16_t)(b[0] | (b[1] << 8)), y = (int16_t)(b[2] | (b[3] << 8)), z = (int16_t)(b[4] | (b[5] << 8));
    f = Vec3(x, -y, z) * 0.003f;  // 0.3 uT/LSB -> gauss; left-handed chip: z not negated (see top)
    return true;
  }
  const char* name() const override { return "IST8310"; }

 private:
  uint8_t addr_ = 0;
};

// LIS3MDL: continuous, +-4 gauss, ultra-high-performance
class Lis3mdl : public MagDriver {
 public:
  bool init() override {
    static const uint8_t addrs[] = {0x1C, 0x1E};
    for (uint8_t a : addrs) {
      uint8_t id = 0;
      if (hal::i2cRead(a, 0x0F, &id, 1) && id == 0x3D) { addr_ = a; break; }
    }
    if (!addr_) return false;
    hal::i2cWrite(addr_, 0x20, 0x7C);  // CTRL1: UHP x/y, 80 Hz
    hal::i2cWrite(addr_, 0x21, 0x00);  // CTRL2: +-4 gauss
    hal::i2cWrite(addr_, 0x23, 0x0C);  // CTRL4: UHP z
    hal::i2cWrite(addr_, 0x22, 0x00);  // CTRL3: continuous
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[6];
    if (!hal::i2cRead(addr_, 0x28 | 0x80, b, 6)) return false;  // auto-increment
    float x = (int16_t)(b[0] | (b[1] << 8)), y = (int16_t)(b[2] | (b[3] << 8)), z = (int16_t)(b[4] | (b[5] << 8));
    f = Vec3(x, -y, -z) * (1.0f / 6842.0f);
    return true;
  }
  const char* name() const override { return "LIS3MDL"; }

 private:
  uint8_t addr_ = 0;
};

// LIS2MDL / IIS2MDC (ST): continuous 100 Hz, temperature compensation, offset cancellation, BDU.
// 1.5 mgauss / LSB. Left-handed (see top).
class Lis2mdl : public MagDriver {
 public:
  bool init() override {
    uint8_t id = 0;
    if (!hal::i2cRead(ADDR, 0x4F, &id, 1) || id != 0x40) return false;
    hal::i2cWrite(ADDR, 0x60, 0x20);  // CFG_REG_A: SOFT_RST
    hal::delayMs(5);
    hal::i2cWrite(ADDR, 0x60, 0x8C);  // CFG_REG_A: COMP_TEMP_EN, 100 Hz, continuous
    hal::i2cWrite(ADDR, 0x61, 0x02);  // CFG_REG_B: OFF_CANC (set / reset every sample)
    hal::i2cWrite(ADDR, 0x62, 0x10);  // CFG_REG_C: BDU
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[6];
    if (!hal::i2cRead(ADDR, 0x68, b, 6)) return false;
    float x = (int16_t)(b[0] | (b[1] << 8)), y = (int16_t)(b[2] | (b[3] << 8)), z = (int16_t)(b[4] | (b[5] << 8));
    f = Vec3(x, -y, z) * 0.0015f;
    return true;
  }
  const char* name() const override { return "LIS2MDL"; }

 private:
  static constexpr uint8_t ADDR = 0x1E;
};

// IST8308 (iSentek): continuous 100 Hz, 16x oversampling, +-500 uT (6.6 LSB / uT). Left-handed (see top).
class Ist8308 : public MagDriver {
 public:
  bool init() override {
    uint8_t id = 0;
    if (!hal::i2cRead(ADDR, 0x00, &id, 1) || id != 0x08) return false;
    hal::i2cWrite(ADDR, 0x32, 0x01);  // CNTL3: soft reset
    hal::delayMs(20);
    uint8_t c3 = 0xFF;
    if (!hal::i2cRead(ADDR, 0x32, &c3, 1) || (c3 & 0x01)) return false;
    hal::i2cWrite(ADDR, 0x34, 0x00);              // CNTL4: +-500 uT
    hal::i2cWrite(ADDR, 0x41, (4 << 3) | 4);      // OSRCNTL: y x16, x / z x16
    hal::i2cWrite(ADDR, 0x31, 0x08);              // CNTL2: continuous 100 Hz
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[6];
    if (!hal::i2cRead(ADDR, 0x11, b, 6)) return false;
    float x = (int16_t)(b[0] | (b[1] << 8)), y = (int16_t)(b[2] | (b[3] << 8)), z = (int16_t)(b[4] | (b[5] << 8));
    f = Vec3(x, -y, z) * 0.001515f;  // 0.1515 uT / LSB
    return true;
  }
  const char* name() const override { return "IST8308"; }

 private:
  static constexpr uint8_t ADDR = 0x0C;
};

// MMC5983MA (MEMSIC): continuous 100 Hz with the chip's own periodic SET (every 100 samples) and automatic
// set / reset; 16-bit output, offset binary, 4096 counts / gauss. The bridge offset left by this mode is
// constant and goes into the compass calibration (ArduPilot removes it with a set / reset pair instead).
class Mmc5983 : public MagDriver {
 public:
  bool init() override {
    uint8_t id = 0;
    if (!hal::i2cRead(ADDR, 0x2F, &id, 1) || id != 0x30) return false;
    hal::i2cWrite(ADDR, 0x0A, 0x80);  // CONTROL1: software reset (10 ms)
    hal::delayMs(15);
    hal::i2cWrite(ADDR, 0x0A, 0x00);  // CONTROL1: bandwidth 100 Hz
    hal::i2cWrite(ADDR, 0x09, 0x20);  // CONTROL0: automatic set / reset
    hal::i2cWrite(ADDR, 0x0B, 0x80 | (3 << 4) | 0x08 | 0x05);  // CONTROL2: periodic set /100, continuous 100 Hz
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[6];
    if (!hal::i2cRead(ADDR, 0x00, b, 6)) return false;  // X, Y, Z: MSB first
    float x = (float)((b[0] << 8) | b[1]) - 32768.0f, y = (float)((b[2] << 8) | b[3]) - 32768.0f,
          z = (float)((b[4] << 8) | b[5]) - 32768.0f;
    f = Vec3(x, -y, -z) * (1.0f / 4096.0f);
    return true;
  }
  const char* name() const override { return "MMC5983MA"; }

 private:
  static constexpr uint8_t ADDR = 0x30;
};

// RM3100 (PNI): continuous measurement of all three axes, cycle count 200 (75 LSB / uT), 24-bit signed.
class Rm3100 : public MagDriver {
 public:
  bool init() override {
    for (uint8_t a = 0x20; a <= 0x23 && !addr_; a++) {
      uint8_t rev = 0;
      if (hal::i2cRead(a, 0x36, &rev, 1) && rev == 0x22) addr_ = a;  // REVID
    }
    if (!addr_) return false;
    for (uint8_t r = 0x04; r <= 0x09; r += 2) {  // cycle counts X, Y, Z = 200
      hal::i2cWrite(addr_, r, 0x00);
      hal::i2cWrite(addr_, (uint8_t)(r + 1), 0xC8);
    }
    hal::i2cWrite(addr_, 0x0B, 0x94);  // TMRC: continuous rate (limited by the cycle count, ~50 Hz)
    hal::i2cWrite(addr_, 0x01, 0x71);  // CMM: X, Y, Z, start
    return true;
  }
  bool read(Vec3& f) override {
    uint8_t b[9];
    if (!hal::i2cRead(addr_, 0x24, b, 9)) return false;
    auto s24 = [](const uint8_t* p) {
      return (float)((int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8)) >> 8);
    };
    f = Vec3(s24(b), -s24(b + 3), -s24(b + 6)) * (1.0f / 7500.0f);  // 75 LSB / uT, 100 uT / gauss
    return true;
  }
  const char* name() const override { return "RM3100"; }

 private:
  uint8_t addr_ = 0;
};

const uint8_t kMagAddr[] = {0x0D, 0x2C, 0x1E, 0x1C, 0x0E, 0x0C, 0x30, 0x20, 0x21, 0x22, 0x23};
const uint8_t kMagAddrCount = sizeof(kMagAddr);

namespace {
constexpr size_t kMagSize =
    MaxSize<Qmc5883l, Qmc5883p, Hmc5883l, Ist8310, Ist8308, Lis3mdl, Lis2mdl, Mmc5983, Rm3100>::v;
DriverSlot<kMagSize> magSlot;

template <class T>
MagDriver* tryMag() {
  T* d = magSlot.make<T, MagDriver>();
  if (d->init()) return d;
  d->~T();
  return nullptr;
}
}  // namespace

MagDriver* probeMag(uint8_t hw) {
  switch (hw) {
    case MAG_NONE: return nullptr;
    case MAG_QMC5883L: return tryMag<Qmc5883l>();
    case MAG_QMC5883P: return tryMag<Qmc5883p>();
    case MAG_HMC5883L: return tryMag<Hmc5883l>();
    case MAG_IST8310: return tryMag<Ist8310>();
    case MAG_IST8308: return tryMag<Ist8308>();
    case MAG_LIS3MDL: return tryMag<Lis3mdl>();
    case MAG_LIS2MDL: return tryMag<Lis2mdl>();
    case MAG_MMC5983: return tryMag<Mmc5983>();
    case MAG_RM3100: return tryMag<Rm3100>();
    default: break;
  }
  MagDriver* d = nullptr;
  if ((d = tryMag<Qmc5883l>()) || (d = tryMag<Qmc5883p>()) || (d = tryMag<Hmc5883l>()) || (d = tryMag<Ist8310>()) ||
      (d = tryMag<Ist8308>()) || (d = tryMag<Lis3mdl>()) || (d = tryMag<Lis2mdl>()))
    return d;
  if ((d = tryMag<Mmc5983>()) || (d = tryMag<Rm3100>())) return d;
  return nullptr;
}

}  // namespace drv
