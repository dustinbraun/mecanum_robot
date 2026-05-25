#include "common.h"
#include "digital_ios.h"

// Pin0 -> D4
// Pin1 -> D6
// Pin2 -> C18
// Pin3 -> C12
// Pin4 -> D5
// Pin5 -> D7

namespace mecbase {
namespace devs {
namespace digital_ios {
namespace {

void config_pin0(uint32_t mask) {
  if(mask&k_pin0_mask) {
    PTD->PDDR |= 1<<4;
  }
  else {
    PTD->PDDR &= ~(1<<4);
  }
}

void config_pin1(uint32_t mask) {
  if(mask&k_pin1_mask) {
    PTD->PDDR |= 1<<6;
  }
  else {
    PTD->PDDR &= ~(1<<6);
  }
}

void config_pin2(uint32_t mask) {
  if(mask&k_pin2_mask) {
    PTC->PDDR |= 1<<18;
  }
  else {
    PTC->PDDR &= ~(1<<18);
  }
}

void config_pin3(uint32_t mask) {
  if(mask&k_pin3_mask) {
    PTD->PDDR |= 1<<5;
  }
  else {
    PTD->PDDR &= ~(1<<5);
  }
}
void config_pin4(uint32_t mask) {
  if(mask&k_pin4_mask) {
    PTD->PDDR |= 1<<7;
  }
  else {
    PTD->PDDR &= ~(1<<7);
  }
}

} // namespace

void init() {
  SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK|SIM_SCGC5_PORTD_MASK;
  PORTD->PCR[ 4] = PORT_PCR_MUX(1)|PORT_PCR_PE_MASK;
  PORTD->PCR[ 6] = PORT_PCR_MUX(1)|PORT_PCR_PE_MASK;
  PORTC->PCR[18] = PORT_PCR_MUX(1)|PORT_PCR_PE_MASK;
  PORTD->PCR[ 5] = PORT_PCR_MUX(1)|PORT_PCR_PE_MASK;
  PORTD->PCR[ 7] = PORT_PCR_MUX(1)|PORT_PCR_PE_MASK;
}

void config(uint32_t mask) {
  config_pin0(mask);
  config_pin1(mask);
  config_pin2(mask);
  config_pin3(mask);
  config_pin4(mask);
}

void set(uint32_t mask) {
  if(mask&k_pin0_mask) {
    PTD->PSOR = 1<<4;
  }
  if(mask&k_pin1_mask) {
    PTD->PSOR = 1<<6;
  }
  if(mask&k_pin2_mask) {
    PTC->PSOR = 1<<18;
  }
  if(mask&k_pin3_mask) {
    PTD->PSOR = 1<<5;
  }
  if(mask&k_pin4_mask) {
    PTD->PSOR = 1<<7;
  }
}

void clr(uint32_t mask) {
  if(mask&k_pin0_mask) {
    PTD->PCOR = 1<<4;
  }
  if(mask&k_pin1_mask) {
    PTD->PCOR = 1<<6;
  }
  if(mask&k_pin2_mask) {
    PTC->PCOR = 1<<18;
  }
  if(mask&k_pin3_mask) {
    PTD->PCOR = 1<<5;
  }
  if(mask&k_pin4_mask) {
    PTD->PCOR = 1<<7;
  }
}

void tog(uint32_t mask) {
  if(mask&k_pin0_mask) {
    PTD->PTOR = 1<<4;
  }
  if(mask&k_pin1_mask) {
    PTD->PTOR = 1<<6;
  }
  if(mask&k_pin2_mask) {
    PTC->PTOR = 1<<18;
  }
  if(mask&k_pin3_mask) {
    PTD->PTOR = 1<<5;
  }
  if(mask&k_pin4_mask) {
    PTD->PTOR = 1<<7;
  }
}

uint32_t is_set() {
  uint32_t mask = 0;
  if(PTD->PDIR&(1<<4)) {
    mask |= k_pin0_mask;
  }
  if(PTD->PDIR&(1<<6)) {
    mask |= k_pin1_mask;
  }
  if(PTC->PDIR&(1<<18)) {
    mask |= k_pin2_mask;
  }
  if(PTD->PDIR&(1<<5)) {
    mask |= k_pin3_mask;
  }
  if(PTD->PDIR&(1<<7)) {
    mask |= k_pin4_mask;
  }
  return mask;
}


} // namespace digital_ios
} // namespace devs
} // namespace mecbase
