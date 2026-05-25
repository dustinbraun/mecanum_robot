#ifndef MECBASE_INVERSE_KINEMATIC_H
#define MECBASE_INVERSE_KINEMATIC_H

#include "common.h"
#include "twist.h"

namespace mecbase {

// Mit der Klasse InverseKinematic wird berechnet, mit welcher (Kreis)Drehzahl die Räder drehen müssen,
// damit der Roboter mit einer bestimmten Geschwindigkeit fährt.
class InverseKinematic {
public:
  void init(float wheel_distance_x, float wheel_distance_y, float wheel_radius);

  void cartesian_vel_to_wheel_vel(const Twist& cartesian_vel, std::array<float, 4>& wheel_vel);

private:
  // Konvertierungsfaktoren: Roboter-Geschwindikeit zu Rad-Geschwindigkeit
  float m_cartesian_trans_to_wheel;
  float m_cartesian_rot_to_wheel;
};

} // namespace mecbase

#endif // MECBASE_INVERSE_KINEMATIC_H
