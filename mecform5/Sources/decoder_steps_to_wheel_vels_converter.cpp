#include "decoder_steps_to_wheel_vels_converter.h"

namespace mecbase {

// Initialisiert die Konvertierung.
// update_period: Gibt an, in welchen festen Zeitabständen (in Sekunden) die Methode update aufgerufen wird.
// steps_period: Gibt an, wie viele Perioden zurückgeschaut werden soll, um die Drehzahlen zu berechnen.
// steps_per_revolution: Gib an, wie viele Schritte pro Radumdrehung erfasst werden.
// init_steps: Die Initialschrittpositonen der Räder.
void DecoderStepsToWheelVelsConverter::init(float update_period, int steps_period,
    float steps_per_revolution, const std::array<int, 4>& init_steps)
{
  m_steps_dif_to_wheel_vel =
      k_pi2/(update_period*static_cast<float>(steps_period)*steps_per_revolution);
  // Die Warteschlange wird mit den Initialschrittpositionen der Räder befüllt.
  // Dies hat den gleichen Effekt, als würde der Roboter für eine gewisse Zeit stillstehen.
  for(size_t i = 0; i < steps_period; i++) {
    m_queue.push_back(init_steps);
  }
}

// Berechnet die aktuellen Kreisdrehzahlen der Räder.
// steps: Die aktuellen Schrittpositionen der Räder
// wheel_vels: Die berechneten Kreisdrehzahlen der Räder.
void DecoderStepsToWheelVelsConverter::update(const std::array<int, 4>& steps, std::array<float, 4>& wheel_vels) {
  const std::array<int, 4>& queued_steps = m_queue.get_front();
  wheel_vels[0] = static_cast<float>(steps[0] - queued_steps[0])*m_steps_dif_to_wheel_vel;
  wheel_vels[1] = static_cast<float>(steps[1] - queued_steps[1])*m_steps_dif_to_wheel_vel;
  wheel_vels[2] = static_cast<float>(steps[2] - queued_steps[2])*m_steps_dif_to_wheel_vel;
  wheel_vels[3] = static_cast<float>(steps[3] - queued_steps[3])*m_steps_dif_to_wheel_vel;
  m_queue.pop_front();
  m_queue.push_back(steps);
}

} // namespace mecbase
