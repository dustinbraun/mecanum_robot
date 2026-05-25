#ifndef MECFORM_DEVS_MOTOR_DECODERS_H
#define MECFORM_DEVS_MOTOR_DECODERS_H

#include "common.h"

namespace mecbase {
namespace devs {
namespace motor_decoders {

void init(int update_rate);

void get_steps(std::array<int, 4>& steps);

} // motor_decoders
} // devs
} // mecbase

#endif // MECFORM_DEVS_MOTOR_DECODERS_H
