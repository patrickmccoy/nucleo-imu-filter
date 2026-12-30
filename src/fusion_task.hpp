// Fusion task: runs the attitude filters (Mahony and the MEKF, side by side) and the vertical
// filter on samples posted by the IMU tasks and barometer readings from the sensor task. One IMU
// feeds them, chosen by kSource; samples from the other are ignored.
#pragma once

#include <cstdint>

#include "FreeRTOS.h"
#include "calibration.hpp"

namespace fusion_task {

enum class Source : uint8_t { Icm20948 = 0, Lsm6dsox = 1 };  // as logged in Attitude frames

// The LSM6DSOX for now: the ICM-20948 breakout has a marginal connection, and its calibration is
// from before it was turned over. Switch back once its replacement is calibrated.
inline constexpr Source kSource = Source::Lsm6dsox;

inline constexpr UBaseType_t kPriority = 3;  // below both IMU tasks: filtering never delays a read
inline constexpr uint32_t kStackWords = 768;

const char* name(Source s);

// From the IMU tasks: calibrated, in the body frame (forward, right, down), boot gyro bias removed.
// Dropped (and counted) when the queue is full; ignored unless src is kSource.
void post_imu(Source src, uint32_t t_us, const cal::Vec3& accel_mps2, const cal::Vec3& gyro_rps);
void post_mag(Source src, uint32_t t_us, const cal::Vec3& mag_uT);
// From the sensor task: a BMP388 reading.
void post_baro(uint32_t t_us, float pressure_pa, float temp_c);

void task(void* arg);

}  // namespace fusion_task
