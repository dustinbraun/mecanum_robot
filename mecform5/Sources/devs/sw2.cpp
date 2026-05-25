#include "common.h"

namespace mecbase {
namespace devs {
namespace sw2 {

bool is_pressed() {
  return !(PTC->PDIR&(1<<6));
}

void init() {
  SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK;
  PTC->PDDR &= ~(1<<6);
  PORTC->PCR[6] = PORT_PCR_MUX(1);
}

} // namespace sw2
} // namespace devs
} // namespace mecbase
