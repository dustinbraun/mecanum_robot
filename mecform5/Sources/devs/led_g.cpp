#include "common.h"

namespace mecbase {
namespace devs {
namespace led_g {

void on() {
  PTE->PCOR = 1<<26;
}
void off() {
  PTE->PSOR = 1<<26;
}
void tog() {
  PTE->PTOR = 1<<26;
}

bool is_on() {
  return !(PTE->PDIR&(1<<26));
}

void init() {
  SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;
  PTE->PDDR |= 1<<26;
  off();
  PORTE->PCR[26] = PORT_PCR_MUX(1);
}

} // namespace led_g
} // namespace devs
} // namespace mecbase
