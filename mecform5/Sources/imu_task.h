#ifndef MECBASE_IMU_TASK_H
#define MECBASE_IMU_TASK_H

#include "common.h"

namespace mecbase {
namespace imu_task {

void init();

void get_orientation(float& x, float& y, float& z);

} // imu_task
} // mecbase

#endif // MECBASE_IMU_TASK_H
