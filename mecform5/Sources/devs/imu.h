#ifndef MECBASE_DEVS_IMU_H
#define MECBASE_DEVS_IMU_H

#include "common.h"
#include "utx/quaternion.h"

namespace mecbase {
namespace devs {
namespace imu {

void init();

void read(float& x, float& y, float &z);

void read(int16_t& x, int16_t& y, int16_t& z);

uint8_t get_status();

void get_orientation(utx::Quaternion& orientation);

void get_orientation(float& x, float& y, float &z);

} // namespace imu
} // namespace devs
} // namespace mecbase

#endif // MECBASE_DEVS_IMU_H
