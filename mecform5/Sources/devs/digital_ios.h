#ifndef MECFORM_DEV_DIGITAL_IOS_H
#define MECFORM_DEV_DIGITAL_IOS_H

#include "common.h"

namespace mecbase {
namespace devs {
namespace digital_ios {

const uint32_t k_pin0_mask = 1<<0;
const uint32_t k_pin1_mask = 1<<1;
const uint32_t k_pin2_mask = 1<<2;
const uint32_t k_pin3_mask = 1<<3;
const uint32_t k_pin4_mask = 1<<4;

void init();

void config(uint32_t mask);

void set(uint32_t mask);
void clr(uint32_t mask);
void tog(uint32_t mask);

uint32_t is_set();

} // namespace digital_ios
} // namespace devs
} // namespace mecbase

#endif // MECFORM_DEV_DIGITAL_IOS_H
