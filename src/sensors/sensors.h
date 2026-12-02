// AllQuad - sensor driver interfaces + auto-detection
//
// Raw sensor axes follow the chip marking (X, Y, Z right-handed, Z out of the top).
// Drivers convert to FRD (x, -y, -z); board alignment is applied afterwards.
#pragma once
#include <new>
#include <stddef.h>
#include "../common/math3d.h"
#include "../config/config.h"
#include "../hal/hal.h"

namespace drv {

using fc::Vec3;

class ImuDriver {
 public:
  virtual ~ImuDriver() {}
  virtual bool init(uint16_t loopHz) = 0;
  virtual bool read(Vec3& gyroRad, Vec3& accMs2) = 0;  // FRD, before board alignment
  virtual const char* name() const = 0;
  // Data-ready pulses on the chip's INT1 pin, used to start the fast loop (the sample is read the
  // moment it exists instead of up to one period late). Sets the output data rate high (several kHz)
  // with the chip's own low-pass filter as anti-alias, and *divider = pulses per loop so the loop runs
  // near loopHz. Returns the pulse rate in Hz, 0 = not supported (the loop stays on the timer).
  virtual uint32_t enableDataReady(uint16_t loopHz, uint8_t* divider) { (void)loopHz; (void)divider; return 0; }
  void setDev(hal::SpiDev d) { dev_ = d; }

 protected:
  hal::SpiDev dev_ = hal::SpiDev::IMU;  // chip select (IMU, or IMU2 for the second IMU)
};

class BaroDriver {
 public:
  virtual ~BaroDriver() {}
  virtual bool init() = 0;
  // Call at 50 Hz. Returns true and fills pa/tempC when a new sample is available.
  virtual bool update(float& pa, float& tempC) = 0;
  virtual const char* name() const = 0;
};

class MagDriver {
 public:
  virtual ~MagDriver() {}
  virtual bool init() = 0;
  virtual bool read(Vec3& gauss) = 0;  // FRD, ~gauss
  virtual const char* name() const = 0;
};

// Chip families the user can pick (imu_hw / baro_hw / mag_hw, Betaflight acc_hardware / baro_hardware /
// mag_hardware). AUTO probes every family; a family probes only its own chips (each still checks its ID).
enum ImuHw : uint8_t {
  IMU_AUTO = 0,
  IMU_MPU,      // MPU6000 / 6500 / 9250 / 9255, ICM-20601 / 20602 / 20608-G / 20689 (SPI)
  IMU_ICM426,   // ICM-42605 / 42622-P / 42686-P / 42688-P, IIM-42652 / 42653
  IMU_ICM456,   // ICM-45605 / 45686
  IMU_BMI088,   // gyro on IMU, accelerometer on IMU2 chip select
  IMU_BMI160,
  IMU_BMI270,
  IMU_LSM6,     // LSM6DS3 / DSL / DSO / DSR, ISM330DHCX / DLC, ASM330LHH
  IMU_LSM6DSV,  // LSM6DSV16X / 32X
  IMU_MPU6050,  // I2C
  IMU_BMI323,
  IMU_HW_COUNT
};
enum BaroHw : uint8_t {
  BARO_AUTO = 0,
  BARO_NONE,
  BARO_BMP280,  // BMP280 / BME280
  BARO_BMP388,  // BMP388 / BMP390
  BARO_BMP58X,  // BMP581 / BMP585
  BARO_DPS310,  // DPS310 / DPS368 / SPL06-001 / SPL07-003
  BARO_MS5611,
  BARO_MS5607,  // same ID as the MS5611 (AUTO tells them apart by the pressure it reads)
  BARO_BMP085,  // BMP085 / BMP180
  BARO_LPS22,   // LPS22HB / LPS22HH / LPS22DF
  BARO_HW_COUNT
};
enum MagHw : uint8_t {
  MAG_AUTO = 0,
  MAG_NONE,
  MAG_QMC5883L,
  MAG_QMC5883P,
  MAG_HMC5883L,  // HMC5883L / HMC5983
  MAG_IST8310,
  MAG_IST8308,
  MAG_LIS3MDL,
  MAG_LIS2MDL,   // LIS2MDL / IIS2MDC
  MAG_MMC5983,
  MAG_RM3100,
  MAG_HW_COUNT
};

// Probe the chosen family (AUTO: all, in a fixed order); return the chip found (nullptr if none). Only the
// driver found occupies RAM: candidates are built one at a time in one buffer per sensor (F411: tight RAM).
ImuDriver* probeImu(uint16_t loopHz, uint8_t hw = IMU_AUTO);
ImuDriver* probeImu2(uint16_t loopHz, const ImuDriver* first);  // second IMU (IMU2 chip select), any SPI type
BaroDriver* probeBaro(uint8_t hw = BARO_AUTO);
MagDriver* probeMag(uint8_t hw = MAG_AUTO);
// I2C addresses the baro / compass families answer on (late detection pings these first)
extern const uint8_t kBaroAddr[], kMagAddr[];
extern const uint8_t kBaroAddrCount, kMagAddrCount;

Vec3 applyAlign(const Vec3& v, fc::Align a);
inline Vec3 toFrd(float x, float y, float z) { return Vec3(x, -y, -z); }
inline int16_t be16(const uint8_t* p) { return (int16_t)((p[0] << 8) | p[1]); }
inline int16_t le16(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }
inline uint16_t le16u(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

constexpr float GYRO_2000DPS = 1.0f / 16.4f * fc::DEG2RAD;  // rad/s per LSB
constexpr float ACC_16G = fc::GRAVITY / 2048.0f;            // m/s^2 per LSB

// largest of the driver classes (size of a role's slot)
template <class... T>
struct MaxSize;
template <class A>
struct MaxSize<A> { static constexpr size_t v = sizeof(A); };
template <class A, class... R>
struct MaxSize<A, R...> {
  static constexpr size_t v = sizeof(A) > MaxSize<R...>::v ? sizeof(A) : MaxSize<R...>::v;
};

// One buffer per sensor role: a candidate driver is constructed in it, kept if init() finds its chip,
// destroyed otherwise. N = the largest driver of the role (checked at compile time where it is used).
template <size_t N>
struct DriverSlot {
  alignas(8) uint8_t mem[N];
  template <class T, class Base>
  T* make() {
    static_assert(sizeof(T) <= N, "driver larger than its slot");
    return new (mem) T();
  }
};

}  // namespace drv
