#include "common.h"
#include "motor_contr.h"

namespace mecbase {

// Aktualisiert den Regler. Die Funktion muss in festen Abständen aufgerufen werden.
// params: Die Regler-Parameter. Die Parameter i, d und t müssen mit dem Zeitabstand (in Sekunden) zwischen den Aufrufen der Funktion multipliziert werden.
float MotorContr::update(const PIDTContrParams& params, float slope, float vel_sp, float vel_pv, float current_pv) {
  float vel_err = m_speed_sp_slope_unit.update(slope, vel_sp) - vel_pv;
  return m_contr.update(params, vel_err);
}

// Setzt den Regler zurück, d.h. alle Speicher werden auf 0 gesetzt.
void MotorContr::reset() {
  m_contr.reset();
  m_speed_sp_slope_unit.reset();
}

} // namespace mecbase


