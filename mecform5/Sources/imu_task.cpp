#include "imu_task.h"
#include "devs/imu.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace imu_task {
namespace {

// Die letzten ausgelesenen Rotationen.
float g_x = 0.0f;
float g_y = 0.0f;
float g_z = 0.0f;

// Die Funktion liest die Rotationen aus den IMU aus.
void update() {
  float x;
  float y;
  float z;
  devs::imu::get_orientation(x, y, z);
  taskENTER_CRITICAL();
  g_x = x;
  g_y = y;
  g_z = z;
  taskEXIT_CRITICAL();
}

void task(void* params) {
  TickType_t tick_count = xTaskGetTickCount();
  for(;;) {
    mem_fence();
    update();
    mem_fence();
    vTaskDelayUntil(&tick_count, 100);
  }
}

} // namespace

void get_orientation(float& x, float& y, float& z) {
  taskENTER_CRITICAL();
  x = g_x;
  y = g_y;
  z = g_z;
  taskEXIT_CRITICAL();
}

void init() {
  xTaskCreate(task, "imu", 256, 0, 2, 0);
}

} // namespace imu_task
} // namespace mecbase
