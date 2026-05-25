#ifndef MECFORM_KINEMATIC_H
#define MECFORM_KINEMATIC_H

#include "common.h"
#include "twist.h"
#include "utx/queue.h"

namespace mecbase {

// Mit der Klasse Kinemaitc wird die Position und Geschwindigkeit des Roboters aus den Schrittpositionen der Räder berechnet.
class Kinematic {
public:
  void init(
      float update_period,
      int vel_period,
      float wheel_distance_x, float wheel_distance_y,
      float wheel_radius,
      float steps_per_wheel_rev,
      const Twist& init_cartesian_pos,
      const std::array<int, 4>& init_wheel_step_pos
      );

  void update(const std::array<int, 4>& wheel_step_pos);

  void update_from_imu(const std::array<int, 4>& wheel_step_pos, float imu_z);

  const Twist& get_cartesian_pos() const;

  const Twist& get_cartesian_vel() const;

private:
  // Position des Roboters.
  Twist m_cartesian_pos;
  // Geschwindigkeit des Roboters.
  Twist m_cartesian_vel;

  // Die letzten Schrittpositionen der Räder von der letzten Aktualisierung.
  std::array<int, 4> m_last_wheel_step_pos;

  // Die aktuelle Position wird bei jeder Aktualisierung in dieser Queue gespeichert.
  utx::Queue<Twist, 100> m_cartesian_pos_queue;

  // Konvertierungsfaktoren um die Schrittpositionen in die Roboterposition zu konvertieren.
  float m_wheel_to_cartesian_trans;
  float m_wheel_to_cartesian_rot;

  // Konvertierungsfaktor um aus der Positionsdifferenz zwischen einer alten Position (aus der Queue) und der aktuellen Position die Geschwindigkeit des Roboters zu bestimmen.
  float m_cartesian_pos_dif_to_cartesian_vel;
};

} // mecbase


#endif // MECFORM_KINEMATIC_H
