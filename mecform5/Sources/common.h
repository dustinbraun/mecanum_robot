#ifndef MECFORM_COMMON_H
#define MECFORM_COMMON_H

#include <assert.h>
#include <stdlib.h>
#include <stdint.h>

#include <array>

namespace mecbase {

constexpr static float k_pi = 3.14159265359f;
constexpr static float k_pi2 = 6.28318530718f;

inline void mem_fence() {
  __asm volatile ("dsb 0xF":::"memory");
  __asm volatile ("isb 0xF":::"memory");
}

} // mecbase

#endif // MECFORM_COMMON_H
