#include "common.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace devs {
namespace motor_pwms {
namespace {

// Speichert die zuletzt gemessenen Ströme.
std::array<float, 4> g_currents;

int g_ftm_mod = 0;

void set_in_a0() {
  PTC->PSOR = 1<<5;
}
void set_in_a1() {
  PTC->PSOR = 1<<0;
}
void set_in_a2() {
  PTC->PSOR = 1<<8;
}
void set_in_a3() {
  PTB->PSOR = 1<<19;
}

void clr_in_a0() {
  PTC->PCOR = 1<<5;
}
void clr_in_a1() {
  PTC->PCOR = 1<<0;
}
void clr_in_a2() {
  PTC->PCOR = 1<<8;
}
void clr_in_a3() {
  PTB->PCOR = 1<<19;
}

void set_in_b0() {
  PTC->PSOR = 1<<7;
}
void set_in_b1() {
  PTC->PSOR = 1<<9;
}
void set_in_b2() {
  PTC->PSOR = 1<<1;
}
void set_in_b3() {
  PTB->PSOR = 1<<18;
}

void clr_in_b0() {
  PTC->PCOR = 1<<7;
}
void clr_in_b1() {
  PTC->PCOR = 1<<9;
}
void clr_in_b2() {
  PTC->PCOR = 1<<1;
}
void clr_in_b3() {
  PTB->PCOR = 1<<18;
}

bool b0_is_set() {
  return PTC->PDIR&(1<<7);
}
bool b1_is_set() {
  return PTC->PDIR&(1<<9);
}
bool b2_is_set() {
  return PTC->PDIR&(1<<1);
}
bool b3_is_set() {
  return PTB->PDIR&(1<<18);
}

void set_duty0(float duty) {
  int cnv = static_cast<int>(duty*static_cast<float>(g_ftm_mod));
  if(cnv >= 0) {
    set_in_a0();
    clr_in_b0();
  }
  else {
    clr_in_a0();
    set_in_b0();
    cnv *= -1;
  }
  if(cnv > g_ftm_mod) {
    cnv = g_ftm_mod;
  }
  cnv = g_ftm_mod - cnv;
  FTM3->CONTROLS[0].CnV = static_cast<uint16_t>(cnv);
}

void set_duty1(float duty) {
  int cnv = static_cast<int>(duty*static_cast<float>(g_ftm_mod));
  if(cnv >= 0) {
    set_in_a1();
    clr_in_b1();
  }
  else {
    clr_in_a1();
    set_in_b1();
    cnv *= -1;
  }
  if(cnv > g_ftm_mod) {
    cnv = g_ftm_mod;
  }
  cnv = g_ftm_mod - cnv;
  FTM3->CONTROLS[1].CnV = static_cast<uint16_t>(cnv);
}

void set_duty2(float duty) {
  int cnv = static_cast<int>(duty*static_cast<float>(g_ftm_mod));
  if(cnv >= 0) {
    set_in_a2();
    clr_in_b2();
  }
  else {
    clr_in_a2();
    set_in_b2();
    cnv *= -1;
  }
  if(cnv > g_ftm_mod) {
    cnv = g_ftm_mod;
  }
  cnv = g_ftm_mod - cnv;
  FTM3->CONTROLS[2].CnV = static_cast<uint16_t>(cnv);
}

void set_duty3(float duty) {
  int cnv = static_cast<int>(duty*static_cast<float>(g_ftm_mod));
  if(cnv >= 0) {
    set_in_a3();
    clr_in_b3();
  }
  else {
    clr_in_a3();
    set_in_b3();
    cnv *= -1;
  }
  if(cnv > g_ftm_mod) {
    cnv = g_ftm_mod;
  }
  cnv = g_ftm_mod - cnv;
  FTM3->CONTROLS[3].CnV = static_cast<uint16_t>(cnv);
}

void init_adcs() {
  SIM->SCGC6 |= SIM_SCGC6_ADC0_MASK;
  SIM->SCGC3 |= SIM_SCGC3_ADC1_MASK;
  ADC0->CFG1 = ADC_CFG1_MODE(3);
  ADC1->CFG1 = ADC_CFG1_MODE(3);
  SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK;
  PORTB->PCR[ 2] = PORT_PCR_MUX(0); // ADC0 Kanal 12
  PORTB->PCR[ 3] = PORT_PCR_MUX(0); // ADC0 Kanal 13
  PORTB->PCR[10] = PORT_PCR_MUX(0); // ADC1 Kanal 14
  PORTB->PCR[11] = PORT_PCR_MUX(0); // ADC1 Kanal 15
  // Erste Messungen starten.
  ADC0->SC1[0] = ADC_SC1_ADCH(12);
  ADC1->SC1[0] = ADC_SC1_ADCH(14);
  // Warten, bis die Messungen abgeschlossen sind.
  while(!(ADC0->SC1[0]&ADC_SC1_COCO_MASK)) {
  }
  while(!(ADC1->SC1[0]&ADC_SC1_COCO_MASK)) {
  }
}

void init_ftm(int pwm_frequency) {
  SIM->SCGC3 |= SIM_SCGC3_FTM3_MASK;
  g_ftm_mod = SystemCoreClock/(static_cast<uint32_t>(pwm_frequency)*4);
  FTM3->MOD = static_cast<uint32_t>(g_ftm_mod);
  FTM3->SC = FTM_SC_PS(0)|FTM_SC_CLKS(1)|FTM_SC_TOIE_MASK|FTM_SC_CPWMS_MASK;
  FTM3->CONTROLS[0].CnV = g_ftm_mod - 1;
  FTM3->CONTROLS[1].CnV = g_ftm_mod - 1;
  FTM3->CONTROLS[2].CnV = g_ftm_mod - 1;
  FTM3->CONTROLS[3].CnV = g_ftm_mod - 1;
  FTM3->CONTROLS[0].CnSC = FTM_CnSC_ELSA_MASK;
  FTM3->CONTROLS[1].CnSC = FTM_CnSC_ELSA_MASK;
  FTM3->CONTROLS[2].CnSC = FTM_CnSC_ELSA_MASK;
  FTM3->CONTROLS[3].CnSC = FTM_CnSC_ELSA_MASK;
  SIM->SCGC5 |= SIM_SCGC5_PORTD_MASK;
  PORTD->PCR[0] = PORT_PCR_MUX(4);
  PORTD->PCR[1] = PORT_PCR_MUX(4);
  PORTD->PCR[2] = PORT_PCR_MUX(4);
  PORTD->PCR[3] = PORT_PCR_MUX(4);

  NVIC_SetPriority(FTM3_IRQn, 0);
  mem_fence();
  NVIC_EnableIRQ(FTM3_IRQn);
}

void init_gpos() {
  SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK|SIM_SCGC5_PORTC_MASK;
  PTC->PDDR |= 1<< 5; // In A0.
  PTC->PDDR |= 1<< 0; // In A1.
  PTC->PDDR |= 1<< 8; // In A2.
  PTB->PDDR |= 1<<19; // In A3.
  PTC->PDDR |= 1<< 7; // In B0.
  PTC->PDDR |= 1<< 9; // In B1.
  PTC->PDDR |= 1<< 1; // In B2.
  PTB->PDDR |= 1<<18; // In B3.
  set_in_a0();
  set_in_a1();
  set_in_a2();
  set_in_a3();
  set_in_b0();
  set_in_b1();
  set_in_b2();
  set_in_b3();
  PORTC->PCR[ 5] = PORT_PCR_MUX(1); // In A0.
  PORTC->PCR[ 0] = PORT_PCR_MUX(1); // In A1.
  PORTC->PCR[ 8] = PORT_PCR_MUX(1); // In A2.
  PORTB->PCR[19] = PORT_PCR_MUX(1); // In A3.
  PORTC->PCR[ 7] = PORT_PCR_MUX(1); // In B0.
  PORTC->PCR[ 9] = PORT_PCR_MUX(1); // In B1.
  PORTC->PCR[ 1] = PORT_PCR_MUX(1); // In B2.
  PORTB->PCR[18] = PORT_PCR_MUX(1); // In B3.
  // Enable.
  PTB->PDDR |= 1<<20;
  PTB->PSOR = 1<<20;
  PORTB->PCR[20] = PORT_PCR_MUX(1);
}

uint16_t measure_adc0() {
  assert(ADC0->SC1[0]&ADC_SC1_COCO_MASK);
  return ADC0->R[0];
}

uint16_t measure_adc1() {
  assert(ADC1->SC1[0]&ADC_SC1_COCO_MASK);
  return ADC1->R[0];
}

void measure_front() {
  g_currents[0] = measure_adc0();
  g_currents[1] = measure_adc1();
  ADC0->SC1[0] = ADC_SC1_ADCH(13);
  ADC1->SC1[0] = ADC_SC1_ADCH(15);
  if(b0_is_set()) {
    g_currents[0] *= -1.0f;
  }
  if(b1_is_set()) {
    g_currents[1] *= -1.0f;
  }
}

void measure_back() {
  g_currents[2] = measure_adc0();
  g_currents[3] = measure_adc1();
  ADC0->SC1[0] = ADC_SC1_ADCH(12);
  ADC1->SC1[0] = ADC_SC1_ADCH(14);
  if(b2_is_set()) {
    g_currents[2] *= -1.0f;
  }
  if(b3_is_set()) {
    g_currents[3] *= -1.0f;
  }
}

void on_ftm_irq() {
  FTM3->SC &= ~FTM_SC_TOF_MASK;
  static bool s_measure_front = false;
  if(s_measure_front) {
    measure_front();
    s_measure_front = false;
  }
  else {
    measure_back();
    s_measure_front = true;
  }
}

} // namespace

void init(int pwm_frequency) {
  init_gpos();
  init_adcs();
  init_ftm(pwm_frequency);
}

void set_dutys(const std::array<float, 4>& dutys) {
  set_duty0(dutys[0]);
  set_duty1(dutys[1]);
  set_duty2(dutys[2]);
  set_duty3(dutys[3]);
}

void brake() {
  FTM3->CONTROLS[0].CnV = g_ftm_mod - 1;
  FTM3->CONTROLS[1].CnV = g_ftm_mod - 1;
  FTM3->CONTROLS[2].CnV = g_ftm_mod - 1;
  FTM3->CONTROLS[3].CnV = g_ftm_mod - 1;
  set_in_a0();
  set_in_a1();
  set_in_a2();
  set_in_a3();
  set_in_b0();
  set_in_b1();
  set_in_b2();
  set_in_b3();
}

void get_currents(std::array<float, 4>& currents) {
  taskENTER_CRITICAL();
  NVIC_DisableIRQ(FTM3_IRQn);
  currents = g_currents;
  mem_fence();
  NVIC_EnableIRQ(FTM3_IRQn);
  taskEXIT_CRITICAL();
}

} // namespace motor_pwms
} // namespace devs
} // namespace mecbase

extern "C" void FTM3_IRQHandler() {
  mecbase::devs::motor_pwms::on_ftm_irq();
}
