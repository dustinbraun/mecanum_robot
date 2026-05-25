#ifndef MECBASE_DEVS_I2C_IMU_H
#define MECBASE_DEVS_I2C_IMU_H

#include "common.h"

namespace mecbase {
namespace devs {
namespace imu_i2c {

void init();

void tx(uint8_t reg, uint8_t data);

uint8_t rx(uint8_t reg);

void rx(uint8_t reg, uint8_t* data, int size);

} // namespace imu_i2c
} // namespace devs
} // naespace mecbase

#endif // MECBASE_DEVS_I2C_IMU_H
