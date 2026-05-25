#include "common.h"
#include "contr_task.h"
#include "devs/uart.h"
#include "devs/led_r.h"
#include "devs/led_g.h"
#include "devs/motor_pwms.h"
#include "devs/imu.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace odom_fb_task {
namespace {

void update() {
  devs::uart::Packet packet;
  packet.header.sequence = 0;
  packet.header.type = devs::uart::k_odom_fb;
  Twist pos;
  Twist vel;
  contr_task::get_pos(pos);
  contr_task::get_vel(vel);

  packet.body.odom_fb.pos.trans.x = pos.trans.x;
  packet.body.odom_fb.pos.trans.y = pos.trans.y;
  packet.body.odom_fb.pos.rot = pos.rot;
  packet.body.odom_fb.vel.trans.x = vel.trans.x;
  packet.body.odom_fb.vel.trans.y = vel.trans.y;
  packet.body.odom_fb.vel.rot = vel.rot;
  devs::uart::tx_packet(*(devs::uart::Packet*)&packet, 28);
}

void task(void* params) {
  TickType_t tick_count = xTaskGetTickCount();
  for(;;) {
    mem_fence();
    update();
    mem_fence();
    // 100 ms warten.
    vTaskDelayUntil(&tick_count, 100);
  }
}

} // namespace

void init() {
  xTaskCreate(task, "odom_fb", 512, 0, 2, 0);
}

} // namespace odom_fb_task
} // namespace mecbase
