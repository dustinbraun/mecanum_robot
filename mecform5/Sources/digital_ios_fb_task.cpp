#include "common.h"
#include "devs/digital_ios.h"
#include "devs/uart.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace digital_ios_fb_task {
namespace {

void tx_fb(uint32_t mask) {
  devs::uart::Packet packet;
  packet.header.type = devs::uart::k_digital_ios_fb;
  packet.header.sequence = 0;
  packet.body.digital_ios_fb.mask = mask;
  devs::uart::tx_packet(packet, 8);
}

// Der Task überprüft alle 20 ms ob sich der Zustand eines frei verwendbaren digitalen Pins verändert hat.
// Wenn sich der Zustand verändert hat, oder seit mindestens 1 Sekunde kein Feedback an den PC gesendet wird,
// werden die aktuellen Zustände an den PC gesendet.
void task(void* params) {
  uint32_t old_mask = devs::digital_ios::is_set();
  TickType_t current_tick_count = xTaskGetTickCount();
  TickType_t last_tx_tick_count = current_tick_count;
  for(;;) {
    mem_fence();

    uint32_t new_mask = devs::digital_ios::is_set();
    // Wurd seit mehr als 1 Sekunde kein Feedback gesendet? Dann senden ...
    if(current_tick_count - last_tx_tick_count >= 1000) {
      last_tx_tick_count = current_tick_count;
      tx_fb(new_mask);
    }
    else {
      // Hat sich der Zustand von mindestens einem Pin geändert? Dann senden ...
      if(new_mask != old_mask) {
        tx_fb(new_mask);
      }
    }
    old_mask = new_mask;

    mem_fence();

    // 20 ms warten.
    vTaskDelayUntil(&current_tick_count, 20);
  }
}

} // namespace

void init() {
  xTaskCreate(task, "dig_ios_fb", 256, 0, 2, 0);
}

} // namespace digital_ios_fb_task
} // namespace mecbase
