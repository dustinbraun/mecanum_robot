#ifndef MECFORM_MOTOR_CONTR_H
#define MECFORM_MOTOR_CONTR_H

#include "common.h"
#include "pidt_contr.h"
#include "slope_unit.h"

namespace mecbase {

// Die Klasse wird zur Motorreglung verwendet.
// Sie implementiert einen PI(D-T1)-Regler mit Sollwert-Rampe.
class MotorContr {
public:
  float update(const PIDTContrParams& params, float slope, float vel_sp, float vel_pv, float current_pv);

  void reset();

private:
  // Der PI(D-T1)-Regler
  PIDTContr m_contr;

  // Sollwert-Rampe.
  SlopeUnit m_speed_sp_slope_unit;
};

} // namespace mecbase

#endif // MECFORM_MOTOR_CONTR_H
