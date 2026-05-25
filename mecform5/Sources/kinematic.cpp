#include "common.h"
#include "kinematic.h"
#include <math.h>

namespace mecbase {

// Initialisiert die Kineamtic.
// update_period: Gibt an in welchen Abständen (in Sekunden) die Funktion update bzw. update_from_imu aufgerufen wird.
// vel_period: Gibt an, wie viele perioden zur Berechnung der Geschwindigkeit betrachetet werden sollen. Ein höherer Wert führt zu genaueren Messungen, die Messung wird dadurch jedoch träger.
// wheel_distance_x: Der Abstand zwischen den Mittelpunkten der Räder entlang der x-Achse.
// wheel_distance_y: Der Abstand zwischen den Mittelpunkten der Räder entlang der y-Achse.
// wheel_radius: Der Radius der Räder.
// steps_per_wheel_rev: Gibt die Anzahl der Schritte an, die pro umdrehung des Rads erfasst werden.
// init_cartesian_pos: Die Initialposition des Roboters.
// init_wheel_step_pos: Die Initialschittpositionen der Räder.
void Kinematic::init(
    float update_period,
    int vel_period,
    float wheel_distance_x,
    float wheel_distance_y, float wheel_radius, float steps_per_wheel_rev, const Twist& init_cartesian_pos, const std::array<int, 4>& init_wheel_step_pos) {
  m_wheel_to_cartesian_trans = 0.25f*wheel_radius/steps_per_wheel_rev*k_pi2;
  m_wheel_to_cartesian_rot = k_pi2*wheel_radius/(2.0f*(wheel_distance_x + wheel_distance_y)*steps_per_wheel_rev);
  m_cartesian_pos = init_cartesian_pos;
  m_last_wheel_step_pos = init_wheel_step_pos;
  m_cartesian_pos_dif_to_cartesian_vel = 1/(update_period*static_cast<float>(vel_period));
  for(int i = 0; i < vel_period; i++) {
    m_cartesian_pos_queue.push_back(init_cartesian_pos);
  }
}

// Aktualisiert die aktuelle Position und Geschwindigkeit des Roboters.
// wheel_step_pos: Die aktuellen Schrittpositionen der Räder.
void Kinematic::update(const std::array<int, 4>& wheel_step_pos) {
  // Die Differenz zwischen der aktuellen und letzten Schrittposition berechnen.
  std::array<int, 4> wheel_step_dif;
  wheel_step_dif[0] = wheel_step_pos[0] - m_last_wheel_step_pos[0];
  wheel_step_dif[1] = wheel_step_pos[1] - m_last_wheel_step_pos[1];
  wheel_step_dif[2] = wheel_step_pos[2] - m_last_wheel_step_pos[2];
  wheel_step_dif[3] = wheel_step_pos[3] - m_last_wheel_step_pos[3];

  m_last_wheel_step_pos = wheel_step_pos;

  // Rotationsänderung berechnen und zur aktuellen Rotation addieren.
  m_cartesian_pos.rot += static_cast<float>(-wheel_step_dif[0] + wheel_step_dif[1] - wheel_step_dif[2] + wheel_step_dif[3])* m_wheel_to_cartesian_rot;

  // Translationsänderung berechnen.
  float dtx = static_cast<float>( wheel_step_dif[0] + wheel_step_dif[1] + wheel_step_dif[2] + wheel_step_dif[3])*m_wheel_to_cartesian_trans;
  float dty = static_cast<float>(-wheel_step_dif[0] + wheel_step_dif[1] + wheel_step_dif[2] - wheel_step_dif[3])*m_wheel_to_cartesian_trans;

  // Translationsänderung um die aktuelle Rotation rotieren und zur aktuellen Translation addieren.
  m_cartesian_pos.trans.x += dtx*cosf(m_cartesian_pos.rot) - dty*sinf(m_cartesian_pos.rot);
  m_cartesian_pos.trans.y += dtx*sinf(m_cartesian_pos.rot) + dty*cosf(m_cartesian_pos.rot);

  // Geschw. berechnen.
  const Twist& queued_pos = m_cartesian_pos_queue.get_front();
  m_cartesian_vel.trans.x = (m_cartesian_pos.trans.x - queued_pos.trans.x)*m_cartesian_pos_dif_to_cartesian_vel;
  m_cartesian_vel.trans.y = (m_cartesian_pos.trans.y - queued_pos.trans.y)*m_cartesian_pos_dif_to_cartesian_vel;
  m_cartesian_vel.rot = (m_cartesian_pos.rot - queued_pos.rot)*m_cartesian_pos_dif_to_cartesian_vel;
  m_cartesian_pos_queue.pop_front();
  m_cartesian_pos_queue.push_back(m_cartesian_pos);
}

// Aktualisiert die aktuelle Position und Geschwindigkeit des Roboters.
// Dabei wird die Rotation nicht aus den Schrittpositionen berechnet, sonder wird durch den Parameter imu_z übergeben.
void Kinematic::update_from_imu(const std::array<int, 4>& wheel_step_pos, float imu_z) {
  // Die Differenz zwischen der aktuellen und letzten Schrittposition berechnen.
  std::array<int, 4> wheel_step_dif;
  wheel_step_dif[0] = wheel_step_pos[0] - m_last_wheel_step_pos[0];
  wheel_step_dif[1] = wheel_step_pos[1] - m_last_wheel_step_pos[1];
  wheel_step_dif[2] = wheel_step_pos[2] - m_last_wheel_step_pos[2];
  wheel_step_dif[3] = wheel_step_pos[3] - m_last_wheel_step_pos[3];

  m_last_wheel_step_pos = wheel_step_pos;

  // Rotationsänderung berechnen und zur aktuellen Rotation addieren.
  m_cartesian_pos.rot = imu_z;

  // Translationsänderung berechnen.
  float dtx = static_cast<float>( wheel_step_dif[0] + wheel_step_dif[1] + wheel_step_dif[2] + wheel_step_dif[3])*m_wheel_to_cartesian_trans;
  float dty = static_cast<float>(-wheel_step_dif[0] + wheel_step_dif[1] + wheel_step_dif[2] - wheel_step_dif[3])*m_wheel_to_cartesian_trans;

  // Translationsänderung um die aktuelle Rotation rotieren und zur aktuellen Translation addieren.
  m_cartesian_pos.trans.x += dtx*cosf(m_cartesian_pos.rot) - dty*sinf(m_cartesian_pos.rot);
  m_cartesian_pos.trans.y += dtx*sinf(m_cartesian_pos.rot) + dty*cosf(m_cartesian_pos.rot);

  // Geschw. berechnen.
  const Twist& queued_pos = m_cartesian_pos_queue.get_front();
  m_cartesian_vel.trans.x = (m_cartesian_pos.trans.x - queued_pos.trans.x)*m_cartesian_pos_dif_to_cartesian_vel;
  m_cartesian_vel.trans.y = (m_cartesian_pos.trans.y - queued_pos.trans.y)*m_cartesian_pos_dif_to_cartesian_vel;
  m_cartesian_vel.rot = (m_cartesian_pos.rot - queued_pos.rot)*m_cartesian_pos_dif_to_cartesian_vel;
  m_cartesian_pos_queue.pop_front();
  m_cartesian_pos_queue.push_back(m_cartesian_pos);
}

// Gibt die aktuelle Position des Roboters zurück.
const Twist& Kinematic::get_cartesian_pos() const {
  return m_cartesian_pos;
}

// Gibt die aktuelle Rotation des Roboters zurück.
const Twist& Kinematic::get_cartesian_vel() const {
  return m_cartesian_vel;
}

} // namespace mecbase
