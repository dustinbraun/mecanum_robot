#include "common.h"

namespace mecbase {
namespace devs {
namespace stop_btn {

void init() {
  SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK;
  PTC->PDDR &= ~((1<<11)|(1<<10));
  PORTC->PCR[11] = PORT_PCR_MUX(1)|PORT_PCR_PE_MASK;
  PORTC->PCR[10] = PORT_PCR_MUX(1)|PORT_PCR_PE_MASK;
}

bool is_pressed() {
  return (!(PTC->PDIR&(1<<11))) || (!(PTC->PDIR&(1<<10)));
}

} // stop_btn
} // devs
} // mecbase
