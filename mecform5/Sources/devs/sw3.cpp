#include "common.h"

namespace mecbase {
namespace devs {
namespace sw3 {

bool is_pressed() {
  return !(PTA->PDIR&(1<<4));
}

void init() {
  SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;
  PTA->PDDR &= ~(1<<4);
  PORTA->PCR[4] = PORT_PCR_MUX(1);
}

} // namespace sw3
} // namespace devs
} // namespace mecbase
