#include "common.h"

namespace mecbase {
namespace devs {
namespace led_b {

void on() {
  PTB->PCOR = 1<<21;
}
void off() {
  PTB->PSOR = 1<<21;
}
void tog() {
  PTB->PTOR = 1<<21;
}

bool is_on() {
  return !(PTB->PDIR&(1<<21));
}

void init() {
  SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK;
  PTB->PDDR |= 1<<21;
  off();
  PORTB->PCR[21] = PORT_PCR_MUX(1);
}

} // namespace led_b
} // namespace devs
} // namespace mecbase
