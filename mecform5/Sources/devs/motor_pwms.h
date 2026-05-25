#ifndef MECFORM_DEVS_MOTOR_PWMS_H
#define MECFORM_DEVS_MOTOR_PWMS_H

#include "common.h"

namespace mecbase {
namespace devs {
namespace motor_pwms {

void init(int pwm_frequency);

void set_dutys(const std::array<float, 4>& dutys);

void brake();

void get_currents(std::array<float, 4>& currents);

} // motor_pwms
} // devs
} // mecbase

#endif // MECFORM_DEVS_MOTOR_PWMS_H
