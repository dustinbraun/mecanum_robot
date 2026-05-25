#include "common.h"
#include "contr_task.h"
#include "imu_task.h"

#include "devs/led_r.h"
#include "devs/led_g.h"
#include "devs/led_b.h"
#include "devs/motor_decoders.h"
#include "devs/motor_pwms.h"
#include "devs/stop_btn.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

#include "decoder_steps_to_wheel_vels_converter.h"
#include "kinematic.h"
#include "inverse_kinematic.h"
#include "motor_contr.h"
#include "twist.h"
#include "status.h"

namespace mecbase {
namespace contr_task {
namespace {

// Die Geschwindigkeit, mit der der Roboter fahren soll.
Twist g_cartesian_vel;

bool g_is_init = false;

// Kovertiert die Schrittpositionen der Räder in die Kreisdrehzahlen der Räder.
DecoderStepsToWheelVelsConverter g_converter;

// Wird zur Berechnung der Odometrie verwendet.
Kinematic g_kinematic;

// Wird zur Berechnung der Rad-Kreisdrehzahlen verwendet, um den Roboter mit einer bestimmten Geschwindigkeit fahren zu lassen.
InverseKinematic g_inverse_kinematic;

// Die verwendeten Motorregler.
std::array<MotorContr, 4> g_motor_contrs;

// Die Parameter der Motorregler.
PIDTContrParams g_motor_contr_params;

// Die Sollwert-Anstiegsrate der Motorregler.
float g_motor_contr_slope;

// Gibt an, wann das letzte mal ein Ping empfangen wurde (in Millisekunden).
int g_last_ping = 0;

// Stellt die Regler so ein, dass das Auto mit der durch den Parameter vel angegebenen Geschwindigkeit fährt.
// wheel_vel_pvs: Die aktuellen Kreisdrehzahlen der Räder.
void set_vel(const Twist& vel, const std::array<float, 4>& wheel_vel_pvs) {
  // wheel_vel_sps gibt die Sollwert-Kreisdrehzahlen der Räder an.
  std::array<float, 4> wheel_vel_sps;
  g_inverse_kinematic.cartesian_vel_to_wheel_vel(vel, wheel_vel_sps);

  // Stomreglung wird derzeit nicht verwendet.
  std::array<float, 4> motor_current_pvs;
  motor_current_pvs[0] = 0.0f;
  motor_current_pvs[1] = 0.0f;
  motor_current_pvs[2] = 0.0f;
  motor_current_pvs[3] = 0.0f;
  //devs::motor_pwms::get_currents(motor_current_pvs);

  // Motorregler aktualisieren.
  std::array<float, 4> pwm_dutys;
  pwm_dutys[0] = g_motor_contrs[0].update(g_motor_contr_params, g_motor_contr_slope, wheel_vel_sps[0], wheel_vel_pvs[0], motor_current_pvs[0]);
  pwm_dutys[1] = g_motor_contrs[1].update(g_motor_contr_params, g_motor_contr_slope, wheel_vel_sps[1], wheel_vel_pvs[1], motor_current_pvs[1]);
  pwm_dutys[2] = g_motor_contrs[2].update(g_motor_contr_params, g_motor_contr_slope, wheel_vel_sps[2], wheel_vel_pvs[2], motor_current_pvs[2]);
  pwm_dutys[3] = g_motor_contrs[3].update(g_motor_contr_params, g_motor_contr_slope, wheel_vel_sps[3], wheel_vel_pvs[3], motor_current_pvs[3]);

  devs::motor_pwms::set_dutys(pwm_dutys);
}

// Wird periodisch aufgerufen, wenn der Roboter im Zustand stopped ist.
void update_stopped() {
  // Soll-Geschwidigkeit auf 0 setzen.
  g_cartesian_vel.trans.x = 0.0f;
  g_cartesian_vel.trans.y = 0.0f;
  g_cartesian_vel.rot = 0.0f;
  // Motoren bremsen.
  devs::motor_pwms::brake();
  // Alle Motorregler zurücksetzen.
  g_motor_contrs[0].reset();
  g_motor_contrs[1].reset();
  g_motor_contrs[2].reset();
  g_motor_contrs[3].reset();
}

// Wird periodisch aufgerufen, wenn der Roboter im Zustand started ist.
void update_started(const std::array<float, 4>& wheel_vel_pvs) {
  set_vel(g_cartesian_vel, wheel_vel_pvs);
}

void update() {
  // Testen, ob seit mehr als 1 Sekunde kein Ping empfangen wurde.
  if(xTaskGetTickCount() - g_last_ping > 1000) {
    status::set(status::k_stopped);
  }

  // Testen, ob der Stoppknopf gedrückt ist.
  if(devs::stop_btn::is_pressed()) {
    status::set(status::k_stopped);
  }

  // Die aktuellen Schrittposition der Räder ermitteln.
  std::array<int, 4> wheel_steps;
  devs::motor_decoders::get_steps(wheel_steps);

  // Die Rotationen ermitteln.
  // Es wird nur die Rotation um die z-Achse verwendet.
  float imu_x;
  float imu_y;
  float imu_z;
  imu_task::get_orientation(imu_x, imu_y, imu_z);

  // Odometrie aktualisieren.
  g_kinematic.update_from_imu(wheel_steps, -imu_z/180.0f*3.14f);

  // Die aktuellen Drehzahlen der Räder ermitteln.
  std::array<float, 4> wheel_vel_pvs;
  g_converter.update(wheel_steps, wheel_vel_pvs);

  if(status::get() == status::k_started) {
    update_started(wheel_vel_pvs);
  }

  if(status::get() == status::k_stopped) {
    update_stopped();
  }
}

void task(void* params) {

  TickType_t tick_count = xTaskGetTickCount();
  for(;;) {
    mem_fence();
    update();
    mem_fence();
    // 2 ms warten.
    vTaskDelayUntil(&tick_count, 2);
  }
}

} // namespace

void cmd_vel(const Twist& vel) {
  taskENTER_CRITICAL();
  if(g_is_init) {
    g_cartesian_vel = vel;
  }
  taskEXIT_CRITICAL();
}

void get_pos(Twist& pos) {
  taskENTER_CRITICAL();
  pos = g_kinematic.get_cartesian_pos();
  taskEXIT_CRITICAL();
}

void get_vel(Twist& vel) {
  taskENTER_CRITICAL();
  vel = g_kinematic.get_cartesian_vel();
  taskEXIT_CRITICAL();
}

void init(float wheel_distance_x, float wheel_distance_y, float wheel_radius, float encoder_steps_per_rev, const PIDTContrParams& motor_contr_params, float slope) {
  float period = 0.002f;

  g_motor_contr_params = motor_contr_params;
  g_motor_contr_params.i_coeff *= period;
  g_motor_contr_params.d_coeff *= period;
  g_motor_contr_params.t_coeff *= period;
  g_motor_contr_slope = slope*period;

  std::array<int, 4> init_steps;
  devs::motor_decoders::get_steps(init_steps);

  Twist init_cartesian_pos;
  init_cartesian_pos.trans.x = 0.0f;
  init_cartesian_pos.trans.y = 0.0f;
  init_cartesian_pos.rot = 0.0f;

  g_kinematic.init(period, 25, wheel_distance_x, wheel_distance_y, wheel_radius, encoder_steps_per_rev, init_cartesian_pos, init_steps);
  g_inverse_kinematic.init(wheel_distance_x, wheel_distance_y, wheel_radius);
  g_converter.init(period, 10, encoder_steps_per_rev, init_steps);

  g_cartesian_vel.trans.x = 0.0f;
  g_cartesian_vel.trans.y = 0.0f;
  g_cartesian_vel.rot = 0.0f;

  mem_fence();
  g_is_init = true;

  mem_fence();
  xTaskCreate(task, "contr", 512, 0, 4, 0);
}

void on_ping() {
  g_last_ping = xTaskGetTickCount();
}

} // namespace contr_task
} // namespace mecbase
