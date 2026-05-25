#ifndef MECFORM_CONTR_TASK_H
#define MECFORM_CONTR_TASK_H

#include "common.h"
#include "twist.h"
#include "pidt_contr.h"

namespace mecbase {
namespace contr_task {

void init(float wheel_distance_x, float wheel_distance_y, float wheel_radius, float encoder_steps_per_rev, const PIDTContrParams& motor_contr_params, float slope);

void on_ping();

void cmd_vel(const Twist& vel);

void get_pos(Twist& pos);
void get_vel(Twist& vel);

} // contr_task
} // mecbase

#endif // MECFORM_CONTR_TASK_H
