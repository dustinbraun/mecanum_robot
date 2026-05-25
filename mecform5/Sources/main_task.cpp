#include "common.h"
#include "contr_task.h"
#include "odom_fb_task.h"
#include "status_fb_task.h"
#include "digital_ios_fb_task.h"
#include "imu_task.h"
#include "assert_impl.h"

#include "status.h"
#include "pidt_contr.h"

#include "devs/led_r.h"
#include "devs/led_g.h"
#include "devs/led_b.h"
#include "devs/uart.h"
#include "devs/motor_decoders.h"
#include "devs/motor_pwms.h"
#include "devs/digital_ios.h"
#include "devs/stop_btn.h"
#include "devs/sw2.h"
#include "devs/sw3.h"
#include "devs/imu_i2c.h"
#include "devs/imu.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace main_task {
namespace {

// Die Funktion wird immer dann aufgerufen, wenn ein Übertragungsfehler erkannt wurde.
// Der Roboter soll bei einem Übertragunsfehler stoppen.
void on_rx_error() {
  status::set(status::k_stopped);
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ ping.
// Beim Empfang dieses Pakets wird der Task contr_task informiert.
// Wenn für eine gewisse Zeit kein Paket vom Typ ping empfangen wurde, wird davon ausgegangen, dass die Verbindung zum PC unterbrochen wurde,
// was dazu führt, dass der Roboter stoppt.
void on_rx_ping_packet(const devs::uart::Packet& packet, int packet_size) {
  if(packet_size == 4) {
    // contr_task informieren, dass ein Ping empfangen wurde.
    contr_task::on_ping();
  }
  else {
    on_rx_error();
  }
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ stop.
// Beim Empfang dieses Pakets wird der Roboter gestoppt.
void on_rx_stop_packet(const devs::uart::Packet& packet, int packet_size) {
  if(packet_size == 4) {
    // In den Zustand stopped wechseln. Der Stopp-Vorgang wird beim nächsten Update des Tasks contr_task verarbeitet.
    status::set(status::k_stopped);
  }
  else {
    on_rx_error();
  }
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ start.
// Sie startet den Roboter.
void on_rx_start_packet(const devs::uart::Packet& packet, int packet_size) {
  if(packet_size == 4) {
    status::set(status::k_started);
  }
  else {
    on_rx_error();
  }
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ cmd_vel.
// Die Leitet das Kommando an den Task contr_task weiter.
void on_rx_cmd_vel_packet(const devs::uart::Packet& packet, int packet_size) {
  if(packet_size == 16) {
    Twist vel;
    vel.trans.x = packet.body.cmd_vel.trans.x;
    vel.trans.y = packet.body.cmd_vel.trans.y;
    vel.rot = packet.body.cmd_vel.rot;
    contr_task::cmd_vel(vel);
  }
  else {
    on_rx_error();
  }
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ init.
// Sie initialisiert den Roboter mit den übertragenen Parametern.
void on_rx_init_packet(const devs::uart::Packet& packet, int packet_size) {
  static bool s_is_init = false;
  if(status::get() == status::k_not_inited) {
    if(packet_size == 48) {
      s_is_init = true;
      float wheel_distance_x = packet.body.init.wheel_distance_x;
      float wheel_distance_y = packet.body.init.wheel_distance_y;
      float wheel_radius = packet.body.init.wheel_radius;
      float encoder_steps_per_rev = packet.body.init.encoder_steps_per_rev;
      PIDTContrParams motor_contr_params;
      motor_contr_params.p_coeff = packet.body.init.motor_contr_p_coeff;
      motor_contr_params.i_coeff = packet.body.init.motor_contr_i_coeff;
      motor_contr_params.d_coeff = packet.body.init.motor_contr_d_coeff;
      motor_contr_params.t_coeff = packet.body.init.motor_contr_t_coeff;
      motor_contr_params.max_i_out = packet.body.init.motor_contr_max_i_value;
      motor_contr_params.max_out = packet.body.init.motor_contr_max_out_value;
      float motor_contr_slope = packet.body.init.motor_contr_slope;
      contr_task::init(wheel_distance_x, wheel_distance_y, wheel_radius, encoder_steps_per_rev, motor_contr_params, motor_contr_slope);
      odom_fb_task::init();
      status::init();
      mem_fence();
    }
  }
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ config_digital_ios.
void on_rx_config_digital_ios_packet(const devs::uart::Packet& packet, int packet_size) {
  if(packet_size == 8) {
    devs::digital_ios::config(packet.body.config_digital_ios.mask);
  }
  else {
    on_rx_error();
  }
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ set_digital_ios.
void on_rx_set_digital_ios_packet(const devs::uart::Packet& packet, int packet_size) {
  if(packet_size == 8) {
    devs::digital_ios::set(packet.body.set_digital_ios.mask);
  }
  else {
    on_rx_error();
  }
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ clr_digital_ios.
void on_rx_clr_digital_ios_packet(const devs::uart::Packet& packet, int packet_size) {
  if(packet_size == 8) {
    devs::digital_ios::clr(packet.body.clr_digital_ios.mask);
  }
  else {
    on_rx_error();
  }
}

// Die Funktion verarbeitet ein empfangenes Paket vom Typ tog_digital_ios.
void on_rx_tog_digital_ios_packet(const devs::uart::Packet& packet, int packet_size) {
  if(packet_size == 8) {
    devs::digital_ios::tog(packet.body.tog_digital_ios.mask);
  }
  else {
    on_rx_error();
  }
}

void task(void* params) {
  // Treiber initialisieren.
  devs::led_r::init();
  devs::led_g::init();
  devs::led_b::init();
  devs::motor_pwms::init(20000);
  // assert_impl darf erst nach der Initialisierung von led_r, led_g, led_b und motor_pwms aktiviert werden,
  // sonst kann das Auslösen einer Assertion selbst zu undefinierten Verhalten führen.
  assert_impl::enable();
  devs::sw2::init();
  devs::sw3::init();
  devs::uart::init(115200);
  devs::motor_decoders::init(40000);
  devs::digital_ios::init();
  devs::stop_btn::init();
  devs::imu_i2c::init();
  devs::imu::init();

  // Weitere Tasks initialisieren.
  status_fb_task::init();
  digital_ios_fb_task::init();
  imu_task::init();

  // Ab jetzt nurnoch eingehende Pakete verarbeiten.
  for(;;) {
    devs::uart::Packet packet;
    int packet_size = devs::uart::rx_packet(packet, sizeof(packet));
    // Ein Paket muss mindestens aus einem Header bestehen (4 Bytes).
    if(packet_size >= 4) {
      switch(packet.header.type) {
      case devs::uart::k_ping:
        on_rx_ping_packet(packet, packet_size);
        break;
      case devs::uart::k_stop:
        on_rx_stop_packet(packet, packet_size);
        break;
      case devs::uart::k_start:
        on_rx_start_packet(packet, packet_size);
        break;
      case devs::uart::k_cmd_vel:
        on_rx_cmd_vel_packet(packet, packet_size);
        break;
      case devs::uart::k_init:
        on_rx_init_packet(packet, packet_size);
        break;
      case devs::uart::k_config_digital_ios:
        on_rx_config_digital_ios_packet(packet, packet_size);
        break;
      case devs::uart::k_set_digital_ios:
        on_rx_set_digital_ios_packet(packet, packet_size);
        break;
      case devs::uart::k_clr_digital_ios:
        on_rx_clr_digital_ios_packet(packet, packet_size);
        break;
      case devs::uart::k_tog_digital_ios:
        on_rx_tog_digital_ios_packet(packet, packet_size);
        break;
      }
    }
    else {
      on_rx_error();
    }
  }
}

}

void init() {
  xTaskCreate(task, "main", 512, 0, 3, 0);
  vTaskStartScheduler();
}

} // main_task
} // mecbase
