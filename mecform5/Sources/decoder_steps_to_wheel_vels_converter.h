#ifndef MECFORM_DECODER_STEPS_TO_WHEEL_VELS_CONVERTER_H
#define MECFORM_DECODER_STEPS_TO_WHEEL_VELS_CONVERTER_H

#include "common.h"
#include "utx/queue.h"

namespace mecbase {

// Mit der Klasse werden aus den Schrittpositionen der Räder die Kreisdrehzahlen der Räder berechnet.
class DecoderStepsToWheelVelsConverter {
public:
  void init(float update_period, int steps_period, float steps_per_revolution, const std::array<int, 4>& init_steps);

  void update(const std::array<int, 4>& steps, std::array<float, 4>& wheel_vels);

private:
  // In der Queue werden bei jedem aufruf der Funktion update die aktuellen Schrittpositionen der Räder gespeichert.
  // Sie wird dann verwendet, um die Schrittposition bei einem vergangenen Update auszulesen dann aus der Differenz zwische der
  // aktuellen und der Vergangenen Schrittposition die aktuelle Drehzahl zu ermitteln.
  utx::Queue<std::array<int, 4>, 100> m_queue;

  // Konvertierungsfaktor
  float m_steps_dif_to_wheel_vel;
};

} // namespace mecbase

#endif // MECFORM_DECODER_STEPS_TO_WHEEL_VELS_CONVERTER_H
