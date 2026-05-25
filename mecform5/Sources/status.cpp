#include "common.h"
#include "status.h"

#include "devs/led_r.h"
#include "devs/led_g.h"
#include "devs/led_b.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace status {
namespace {

int g_status = k_not_inited;

} // namespace

void init() {
  taskENTER_CRITICAL();
  g_status = k_stopped;
  devs::led_g::off();
  devs::led_b::on();
  taskEXIT_CRITICAL();
}

int get() {
  taskENTER_CRITICAL();
  int status = g_status;
  taskEXIT_CRITICAL();
  return status;
}

void set(int status) {
  taskENTER_CRITICAL();
  // Der Roboter muss entweder im Zustand stopped oder started sein.
  // Um aus den Zustand not_inited zu wechseln, muss die Funktion init verwendet werden.
  assert(status == k_stopped || status == k_started);
  if(g_status != k_not_inited) {
    if(status == k_stopped) {
      devs::led_g::off();
      devs::led_b::on();
    }
    if(status == k_started) {
      devs::led_g::on();
      devs::led_b::off();
    }
    g_status = status;
  }
  taskEXIT_CRITICAL();
}

} // namespace status
} // namespace mecbase
