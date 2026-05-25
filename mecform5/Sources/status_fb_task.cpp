#include "common.h"
#include "status_fb_task.h"
#include "status.h"

#include "devs/uart.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace status_fb_task {
namespace {

void update() {
  int status = status::get();
  devs::uart::Packet packet;
  packet.header.type = devs::uart::k_status_fb;
  packet.body.status_fb.status = status;
  devs::uart::tx_packet(packet, 8);
}

void task(void* params) {
  TickType_t tick_count = xTaskGetTickCount();
  for(;;) {
    mem_fence();
    update();
    mem_fence();
    vTaskDelayUntil(&tick_count, 500);
  }
}

} // namespace

void init() {
  mem_fence();
  xTaskCreate(task, "status_fb", 256, 0, 2, 0);
}

} // namespace init
} // namespace mecbase
