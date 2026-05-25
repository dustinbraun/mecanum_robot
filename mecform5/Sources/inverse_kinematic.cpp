#include "common.h"
#include "inverse_kinematic.h"

namespace mecbase {

// Initialisiert die inverse Kinematik.
// wheel_distance_x: Abstand zwischen den Mittelpunkten der Räder entlang der x-Achse.
// wheel_distance_y: Abstand zwischen den Mittelpunkten der Räder entlang der y-Achse.
// wheel_radius: Radius der Räder
void InverseKinematic::init(float wheel_distance_x, float wheel_distance_y, float wheel_radius) {
  m_cartesian_trans_to_wheel = 1.0f/wheel_radius;
  m_cartesian_rot_to_wheel = (wheel_distance_x + wheel_distance_y)/(2.0f*wheel_radius);
}

// Berechnet welche Kreisdrehzahl die Räder haben müssen, damit der Roboter mit einer bestimmten Geschwindigkeit fährt.
// cartesian_vel: Vorgabegeschwindigkeit des Roboters
// wheel_vel: Berechnete Kreisdrehzahlen der Räder.
void InverseKinematic::cartesian_vel_to_wheel_vel(const Twist& cartesian_vel, std::array<float, 4>& wheel_vel) {
  wheel_vel[0] = (cartesian_vel.trans.x - cartesian_vel.trans.y)*m_cartesian_trans_to_wheel - cartesian_vel.rot*m_cartesian_rot_to_wheel;
  wheel_vel[1] = (cartesian_vel.trans.x + cartesian_vel.trans.y)*m_cartesian_trans_to_wheel + cartesian_vel.rot*m_cartesian_rot_to_wheel;
  wheel_vel[2] = (cartesian_vel.trans.x + cartesian_vel.trans.y)*m_cartesian_trans_to_wheel - cartesian_vel.rot*m_cartesian_rot_to_wheel;
  wheel_vel[3] = (cartesian_vel.trans.x - cartesian_vel.trans.y)*m_cartesian_trans_to_wheel + cartesian_vel.rot*m_cartesian_rot_to_wheel;
}

} // namespace mecbase
