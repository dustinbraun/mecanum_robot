#include "imu_i2c.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace devs {
namespace imu_i2c {
namespace {

const uint8_t k_slave_addr = 0x28;

void start() {
  I2C0->C1 = I2C_C1_IICEN_MASK|I2C_C1_MST_MASK|I2C_C1_TX_MASK;
}

void repeated_start() {
  I2C0->C1 = I2C_C1_IICEN_MASK|I2C_C1_MST_MASK|I2C_C1_TX_MASK|I2C_C1_RSTA_MASK;
}

void stop() {
  I2C0->C1 = I2C_C1_IICEN_MASK;
}

void enter_rx_mode() {
  I2C0->C1 &= ~I2C_C1_TX_MASK;
}

void disable_ack() {
  I2C0->C1 |= I2C_C1_TXAK_MASK;
}

void enable_ack() {
  I2C0_C1 &= ~I2C_C1_TXAK_MASK;
}

void wait() {
  while((I2C0->S&I2C_S_IICIF_MASK) == 0) {
  }
  I2C0->S |= I2C_S_IICIF_MASK;
}

} // namespace

void init() {
  SIM->SCGC4 |= SIM_SCGC4_I2C0_MASK;
  I2C0->F = I2C_F_MULT(0)|I2C_F_ICR(20);
  I2C0->C1 = I2C_C1_IICEN_MASK;
  SIM->SCGC5 |= SIM_SCGC5_PORTE_MASK;
  PORTE->PCR[24] = PORT_PCR_MUX(5); // SCL
  PORTE->PCR[25] = PORT_PCR_MUX(5); // SDA
}

void tx(uint8_t reg, uint8_t data) {
  start();
  I2C0->D = k_slave_addr<<1;
  wait();
  I2C0->D = reg;
  wait();
  I2C0->D = data;
  wait();
  stop();
  for(int i = 0; i < 1000; i++) {
    __asm("nop");
  }
}

uint8_t rx(uint8_t reg) {
  start();
  I2C0->D = k_slave_addr<<1;
  wait();
  I2C0->D = reg;
  wait();
  repeated_start();
  I2C0->D = (k_slave_addr<<1)|0x01;
  wait();
  enter_rx_mode();
  disable_ack();
  uint8_t rxed_byte = I2C0->D;
  wait();
  stop();
  rxed_byte = I2C0->D;
  return rxed_byte;
}

void rx(uint8_t reg, uint8_t* data, int size) {
  start();
  I2C0->D = k_slave_addr<<1;
  wait();
  I2C0->D = reg;
  wait();
  repeated_start();
  I2C0->D = (k_slave_addr<<1)|0x01;
  wait();
  enter_rx_mode();
  enable_ack();
  uint8_t dummy_read = I2C0->D;
  wait();
  int i = 0;
  for(; i < size - 2; i++) {
    data[i] = I2C0->D;
    wait();
  }
  disable_ack();
  data[i] = I2C0->D;
  i++;
  wait();
  stop();
  data[i] = I2C0->D;
}

} // namespace imu_i2c
} // namespace devs
} // naespace mecbase

//extern "C" void I2C0_IRQHandler() {
//  mecbase::devs::imu_i2c::on_irq();
//}
