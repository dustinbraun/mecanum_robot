#include "common.h"

namespace mecbase {
namespace devs {
namespace led_r {



void on() {
  PTB->PCOR = 1<<22;
}
void off() {
  PTB->PSOR = 1<<22;
}
void tog() {
  PTB->PTOR = 1<<22;
}

bool is_on() {
  return !(PTB->PDIR&(1<<22));
}

void init() {
  SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK;
  PTB->PDDR |= 1<<22;
  off();
  PORTB->PCR[22] = PORT_PCR_MUX(1);
}

} // namespace led_r
} // namespace devs
} // namespace mecbase
