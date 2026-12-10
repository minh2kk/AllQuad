// AllQuad - application wiring: creates the tasks and connects drivers, links and modules.
//
//  task       rate        prio  core  owns
//  fast       1-2 kHz     6     1     IMU SPI, filters, AHRS, rate PID, mixer, motors
//  io         500 Hz      5     0     RX (CRSF/SBUS/iBUS + CRSF telemetry), GPS, ESC telemetry, rangefinder
//  control    250 Hz      4     1     estimator (Kalman), arming, failsafe, modes, navigation, outer loops
//  sensors    100 Hz      3     0     I2C: baro, compass (+calibration); battery; LED & buzzer
//  telemetry  100 Hz      2     0     MAVLink, MSP, CLI, OSD (MAX7456 / DisplayPort)
//  logger     bb_rate_hz  1     0     blackbox
#pragma once
#include "../sensors/sensors.h"

namespace app {

constexpr const char* VERSION = "2.3.0";  // the only place to change it (tools/make_pages.py reads it)

// VERSION as numbers (MAVLink AUTOPILOT_VERSION, MSP FC_VERSION): "a.b.c"
constexpr int versionPart(const char* s, int idx) {
  int part = 0, v = 0;
  for (; *s; s++) {
    if (*s == '.') { if (part == idx) return v; part++; v = 0; }
    else if (*s >= '0' && *s <= '9') v = v * 10 + (*s - '0');
  }
  return part == idx ? v : 0;
}
constexpr int VERSION_MAJOR = versionPart(VERSION, 0), VERSION_MINOR = versionPart(VERSION, 1),
              VERSION_PATCH = versionPart(VERSION, 2);

struct Drivers {
  drv::ImuDriver* imu;
  drv::BaroDriver* baro;
  drv::MagDriver* mag;
  drv::ImuDriver* imu2 = nullptr;  // second IMU (failover), optional
};

void loadConfig();
// Opens ports, configures GPS, creates all tasks. Does not start the STM32 scheduler.
void start(const Drivers& d, bool configureGps = true);
// Firmware entry points (called from Arduino setup()/loop())
void firmwareSetup();
void firmwareLoop();

const Drivers& drivers();
// hardware in the loop (comms/hitl): the simulated sensors replace the real drivers until reboot
void hitlSwap();

}  // namespace app
