#include "common.h"
#include "utx/quad_decoder.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace devs {
namespace motor_decoders {
namespace {

std::array<utx::QuadDecoder, 4> g_quad_decoders;

bool get_phase_a0() {
  return PTC->PDIR&(1<<3);
}
bool get_phase_a1() {
  return PTA->PDIR&(1<<2);
}
bool get_phase_a2() {
  return PTA->PDIR&(1<<1);
}
bool get_phase_a3() {
  return PTC->PDIR&(1<<17);
}

bool get_phase_b0() {
  return PTC->PDIR&(1<<2);
}
bool get_phase_b1() {
  return PTB->PDIR&(1<<23);
}
bool get_phase_b2() {
  return PTB->PDIR&(1<<9);
}
bool get_phase_b3() {
  return PTC->PDIR&(1<<16);
}

void on_pit_irq() {
  PIT->CHANNEL[0].TFLG = PIT_TFLG_TIF_MASK;
  g_quad_decoders[0].update(get_phase_a0(), get_phase_b0());
  g_quad_decoders[1].update(get_phase_a1(), get_phase_b1());
  g_quad_decoders[2].update(get_phase_a2(), get_phase_b2());
  g_quad_decoders[3].update(get_phase_a3(), get_phase_b3());
}

void init_phase_gpis() {
  SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK|SIM_SCGC5_PORTB_MASK|SIM_SCGC5_PORTC_MASK;
  PTC->PDDR &= ~(1<< 3); // Phase A 0
  PTA->PDDR &= ~(1<< 2); // Phase A 1
  PTA->PDDR &= ~(1<< 1); // Phase A 2
  PTC->PDDR &= ~(1<<17); // Phase A 3
  PTC->PDDR &= ~(1<< 2); // Phase B 0
  PTB->PDDR &= ~(1<<23); // Phase B 1
  PTB->PDDR &= ~(1<< 9); // Phase B 2
  PTC->PDDR &= ~(1<<16); // Phase B 3
  PORTC->PCR[ 3] = PORT_PCR_MUX(1); // Phase A 0
  PORTA->PCR[ 2] = PORT_PCR_MUX(1); // Phase A 1
  PORTA->PCR[ 1] = PORT_PCR_MUX(1); // Phase A 2
  PORTC->PCR[17] = PORT_PCR_MUX(1); // Phase A 3
  PORTC->PCR[ 2] = PORT_PCR_MUX(1); // Phase B 0
  PORTB->PCR[23] = PORT_PCR_MUX(1); // Phase B 1
  PORTB->PCR[ 9] = PORT_PCR_MUX(1); // Phase B 2
  PORTC->PCR[16] = PORT_PCR_MUX(1); // Phase B 3
}

void init_quad_decoders() {
  g_quad_decoders[0].init(get_phase_a0(), get_phase_b0());
  g_quad_decoders[1].init(get_phase_a1(), get_phase_b1());
  g_quad_decoders[2].init(get_phase_a2(), get_phase_b2());
  g_quad_decoders[3].init(get_phase_a3(), get_phase_b3());
}

void init_pit(int update_rate) {
  SIM->SCGC6 |= SIM_SCGC6_PIT_MASK;
  (void)PIT->MCR;
  PIT->MCR = 0;
  PIT->CHANNEL[0].LDVAL = SystemCoreClock/(update_rate*2);
  PIT->CHANNEL[0].TCTRL = PIT_TCTRL_TEN_MASK|PIT_TCTRL_TIE_MASK;
  NVIC_SetPriority(PIT0_IRQn, 0);
  mem_fence();
  NVIC_EnableIRQ(PIT0_IRQn);
}

} // namespace

void init(int update_rate) {
  init_phase_gpis();
  init_quad_decoders();
  init_pit(update_rate);
}

void get_steps(std::array<int, 4>& steps) {
  taskENTER_CRITICAL();
  NVIC_DisableIRQ(PIT0_IRQn);
  steps[0] = g_quad_decoders[0].get_position();
  steps[1] = g_quad_decoders[1].get_position();
  steps[2] = g_quad_decoders[2].get_position();
  steps[3] = g_quad_decoders[3].get_position();
  mem_fence();
  NVIC_EnableIRQ(PIT0_IRQn);
  taskEXIT_CRITICAL();
}

} // motor_decoders
} // devs
} // mecbase

extern "C" void PIT0_IRQHandler() {
  mecbase::devs::motor_decoders::on_pit_irq();
}
